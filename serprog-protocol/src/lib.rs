//! Implementation of the flashrom `serprog` protocol, generic over the
//! transport (`embedded_io_async::Read + Write`) and the programmer hardware
//! ([`ProgrammerHal`]), so the protocol logic can be unit-tested on the host.

#![no_std]

pub mod spi_clock;

use core::future::{Future, pending, poll_fn};
use core::ops::Range;
use core::pin::pin;
use core::task::Poll;

use embedded_io_async::{Read, Write};

pub const S_CMD_NOP: u8 = 0x00;
pub const S_CMD_Q_IFACE: u8 = 0x01;
pub const S_CMD_Q_CMDS: u8 = 0x02;
pub const S_CMD_Q_PGMNAME: u8 = 0x03;
pub const S_CMD_Q_SERBUF: u8 = 0x04;
pub const S_CMD_Q_BUSTYPE: u8 = 0x05;
pub const S_CMD_Q_WRNMAXLEN: u8 = 0x08;
pub const S_CMD_SYNCNOP: u8 = 0x10;
pub const S_CMD_Q_RDNMAXLEN: u8 = 0x11;
pub const S_CMD_S_BUSTYPE: u8 = 0x12;
pub const S_CMD_O_SPIOP: u8 = 0x13;
pub const S_CMD_S_SPIFREQ: u8 = 0x14;
pub const S_CMD_S_PINSTATE: u8 = 0x15;
/// Experimental: not part of the serprog specification.
pub const S_CMD_O_SPIPOLL: u8 = 0x19;

pub const S_ACK: u8 = 0x06;
pub const S_NAK: u8 = 0x15;

/// Bus type bit for SPI in `Q_BUSTYPE`/`S_BUSTYPE` masks.
pub const BUS_SPI: u8 = 1 << 3;

/// Maximum write/read length of a single SPI operation.
pub const BUF_SIZE: usize = 4096;

/// Maximum write length reported to the host.
///
/// The serprog spec defines it as the limit for the whole write phase of an
/// SPI operation, but flashrom applies it to the data only and adds the opcode
/// and an address of up to 4 bytes on top. Reporting 5 bytes less than what is
/// accepted works for both.
const REPORTED_MAX_WRITE_LEN: usize = BUF_SIZE - 5;

/// `len` as the 24-bit little-endian length of a serprog message.
const fn le24(len: usize) -> [u8; 3] {
    assert!(len < 1 << 24);
    let [b0, b1, b2, ..] = len.to_le_bytes();
    [b0, b1, b2]
}

/// ACK and `len` as a 24-bit length: the response to the length queries.
const fn ack_le24(len: usize) -> [u8; 4] {
    let [b0, b1, b2] = le24(len);
    [S_ACK, b0, b1, b2]
}

const RESP_Q_SERBUF: [u8; 3] = {
    let [b0, b1, b2] = le24(BUF_SIZE);
    // The serial buffer size is reported in 16 bits.
    assert!(b2 == 0);
    [S_ACK, b0, b1]
};
const RESP_Q_WRNMAXLEN: [u8; 4] = ack_le24(REPORTED_MAX_WRITE_LEN);
const RESP_Q_RDNMAXLEN: [u8; 4] = ack_le24(BUF_SIZE);

/// How a session uses its transport, see [`SerProg::run`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SessionParams {
    /// Longer reads are split into pieces of this size, and each piece is sent
    /// to the host while the next one is read from the target. Should make up
    /// full packets of the transport. Must not be 0.
    pub read_chunk: usize,
    /// How much of a piece to hand to the transport before starting the next
    /// SPI transfer. Starting one takes the CPU a while, and this keeps the
    /// transport busy in the meantime.
    pub send_ahead: usize,
    /// End the session after the host has been silent for this long between
    /// commands, with the target powered off. `None` to wait forever.
    pub quiet_timeout_ms: Option<u32>,
}

impl SessionParams {
    /// Full-speed USB, with packets of 64 bytes.
    pub const USB: Self = Self {
        read_chunk: 512,
        send_ahead: 64,
        quiet_timeout_ms: None,
    };

    /// TCP with segments of up to `mss` bytes. Nothing is sent ahead: it would
    /// go out as a segment of its own.
    #[must_use]
    pub const fn tcp(mss: usize) -> Self {
        Self {
            read_chunk: mss,
            send_ahead: 0,
            quiet_timeout_ms: None,
        }
    }
}

/// How long the host may stay silent in the middle of a command before the
/// command is dropped.
///
/// To synchronize, flashrom sends 8 NOPs, stays silent for 1 s and then sends
/// SYNCNOPs up to 0.5 s apart. If its previous run died mid-command, the NOPs
/// are consumed as the rest of that command, so the timeout has to expire
/// within the 1 s pause for the SYNCNOPs to be seen as commands.
const COMMAND_TIMEOUT_MS: u32 = 700;

/// How long the host may neither send commands nor read responses while the
/// output drivers are enabled, before it is considered dead and the target is
/// powered off.
const IDLE_TIMEOUT_MS: u32 = 10_000;

/// The longest time [`S_CMD_O_SPIPOLL`] waits for the target, whatever the host
/// asks for: a host that died in the meantime isn't noticed.
const MAX_POLL_US: u32 = IDLE_TIMEOUT_MS * 1000;

/// Error from a [`ProgrammerHal`] operation; reported to the host as a NAK.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HalError;

/// Board-specific operations behind the serprog protocol.
#[allow(async_fn_in_trait)]
pub trait ProgrammerHal {
    /// Assert or release the chip select of the target.
    fn spi_select(&mut self, select: bool);

    /// Full-duplex SPI transfer, in place. Doesn't touch the chip select: an
    /// SPI operation may consist of several transfers. Dropping the future
    /// must stop the transfer.
    async fn spi_transfer_in_place(&mut self, buf: &mut [u8]) -> Result<(), HalError>;

    /// Set the fastest SPI clock not exceeding `hz`, or the slowest supported
    /// one if there is none (see [`spi_clock`]); returns the actual frequency
    /// in Hz.
    ///
    /// # Errors
    ///
    /// The hardware rejected the clock configuration.
    fn set_spi_frequency(&mut self, hz: u32) -> Result<u32, HalError>;

    /// Enable/disable target power and bus buffers, including any settle
    /// delay the hardware needs.
    async fn set_output_drivers(&mut self, enable: bool);
}

/// Time source for the protocol timeouts. Separate from [`ProgrammerHal`],
/// because a timeout can run during an SPI transfer.
#[allow(async_fn_in_trait)]
pub trait Timer {
    /// Wait for `ms` milliseconds. The future may be dropped early.
    async fn delay_ms(&mut self, ms: u32);

    /// A clock in microseconds, which wraps around.
    fn now_us(&mut self) -> u32;
}

/// Let other tasks run.
async fn yield_now() {
    let mut yielded = false;
    poll_fn(|cx| {
        if yielded {
            return Poll::Ready(());
        }
        yielded = true;
        cx.waker().wake_by_ref();
        Poll::Pending
    })
    .await;
}

/// Transport-level error; terminates the session. Recoverable protocol-level
/// errors are reported to the host as NAK instead.
#[derive(Debug)]
pub enum Error<E> {
    /// The input stream ended.
    UnexpectedEof,
    /// Underlying transport error.
    Io(E),
}

/// Run `fut`, giving up with `None` after `timeout_ms`, if there is a timeout.
async fn with_timeout<F: Future, T: Timer>(
    fut: F,
    timer: &mut T,
    timeout_ms: Option<u32>,
) -> Option<F::Output> {
    let mut fut = pin!(fut);
    let mut timeout = pin!(async {
        match timeout_ms {
            Some(ms) => timer.delay_ms(ms).await,
            None => pending().await,
        }
    });
    poll_fn(|cx| match fut.as_mut().poll(cx) {
        Poll::Ready(out) => Poll::Ready(Some(out)),
        Poll::Pending => timeout.as_mut().poll(cx).map(|()| None),
    })
    .await
}

/// Run both futures to completion. `a` is polled first, and once more after
/// `b`: if it completed while `b` was busy, this saves a trip through the
/// executor.
async fn join<A: Future, B: Future>(a: A, b: B) -> (A::Output, B::Output) {
    let mut a = pin!(a);
    let mut b = pin!(b);
    let mut a_out = None;
    let mut b_out = None;
    poll_fn(|cx| {
        for _ in 0..2 {
            if a_out.is_none()
                && let Poll::Ready(out) = a.as_mut().poll(cx)
            {
                a_out = Some(out);
            }
            if b_out.is_none()
                && let Poll::Ready(out) = b.as_mut().poll(cx)
            {
                b_out = Some(out);
            }
            match (a_out.take(), b_out.take()) {
                (Some(a), Some(b)) => return Poll::Ready((a, b)),
                // Only `b` completing makes another poll of `a` worthwhile.
                (a, None) => {
                    a_out = a;
                    break;
                }
                (a, b) => (a_out, b_out) = (a, b),
            }
        }
        Poll::Pending
    })
    .await
}

/// Write all of `data` without flushing. Returns `false` if the host doesn't
/// read it for `timeout_ms`; the rest of the data is dropped then.
/// `IO::write` must be cancel safe.
async fn send<IO: Write, T: Timer>(
    io: &mut IO,
    timer: &mut T,
    mut data: &[u8],
    timeout_ms: Option<u32>,
) -> Result<bool, Error<IO::Error>> {
    while !data.is_empty() {
        match with_timeout(io.write(data), timer, timeout_ms).await {
            None => return Ok(false),
            Some(Ok(0)) => return Err(Error::UnexpectedEof),
            Some(Ok(n)) => data = &data[n..],
            Some(Err(e)) => return Err(Error::Io(e)),
        }
    }
    Ok(true)
}

/// How an SPI operation ended.
enum SpiOp {
    /// The part of the buffer that is still to be sent to the host.
    Done(Range<usize>),
    /// The first transfer failed, nothing has been sent to the host.
    Failed,
    /// A later transfer failed, after the ACK had been sent.
    Truncated,
    /// The host doesn't read the response.
    HostTimeout,
}

pub struct SerProg<IO, HAL, T> {
    io: IO,
    hal: HAL,
    timer: T,
    params: SessionParams,
    drivers_enabled: bool,
    /// The target was powered off because of [`IDLE_TIMEOUT_MS`], and the host
    /// hasn't set the driver state since.
    idle_power_off: bool,
}

impl<IO, HAL, T> SerProg<IO, HAL, T>
where
    IO: Read + Write,
    HAL: ProgrammerHal,
    T: Timer,
{
    pub const fn new(io: IO, hal: HAL, timer: T) -> Self {
        Self {
            io,
            hal,
            timer,
            params: SessionParams::USB,
            drivers_enabled: false,
            idle_power_off: false,
        }
    }

    /// The transport, for use between sessions.
    pub const fn io_mut(&mut self) -> &mut IO {
        &mut self.io
    }

    /// Fill `buf` with the arguments or payload of the current command.
    ///
    /// Returns `false` if the host went silent for [`COMMAND_TIMEOUT_MS`].
    async fn read_args(&mut self, buf: &mut [u8]) -> Result<bool, Error<IO::Error>> {
        self.read_full(buf, Some(COMMAND_TIMEOUT_MS)).await
    }

    /// The timeout for waiting for the host between commands.
    fn idle_timeout(&self) -> Option<u32> {
        self.drivers_enabled.then_some(IDLE_TIMEOUT_MS)
    }

    async fn set_output_drivers(&mut self, enable: bool) {
        self.drivers_enabled = enable;
        self.idle_power_off = false;
        self.hal.set_output_drivers(enable).await;
    }

    /// Power off the target because the host seems to be dead.
    async fn power_off_idle(&mut self) {
        self.set_output_drivers(false).await;
        self.idle_power_off = true;
    }

    /// Send a response. Returns `false` if the host doesn't read it and the
    /// idle timeout expires; the rest of the response is dropped then.
    /// `IO::write` and `IO::flush` must be cancel safe.
    async fn respond(&mut self, resp: &[u8]) -> Result<bool, Error<IO::Error>> {
        let timeout_ms = self.idle_timeout();
        if !send(&mut self.io, &mut self.timer, resp, timeout_ms).await? {
            return Ok(false);
        }
        match with_timeout(self.io.flush(), &mut self.timer, timeout_ms).await {
            None => Ok(false),
            Some(result) => result.map(|()| true).map_err(Error::Io),
        }
    }

    /// Perform an SPI operation: send the first `write_len` bytes of `buf` to
    /// the target and fill the rest from it.
    async fn spi_op(
        &mut self,
        buf: &mut [u8],
        write_len: usize,
    ) -> Result<SpiOp, Error<IO::Error>> {
        self.hal.spi_select(true);
        let result = self.spi_op_selected(buf, write_len).await;
        self.hal.spi_select(false);
        result
    }

    /// The part of [`Self::spi_op`] with the chip select asserted.
    async fn spi_op_selected(
        &mut self,
        buf: &mut [u8],
        write_len: usize,
    ) -> Result<SpiOp, Error<IO::Error>> {
        let timeout_ms = self.idle_timeout();
        let SessionParams {
            read_chunk,
            send_ahead,
            ..
        } = self.params;

        // Together with the ACK, the first piece makes up read_chunk bytes.
        let mut next_len = buf.len().min(write_len + read_chunk - 1);
        let mut unsent = 0..0;

        // The first pass has nothing to send yet.
        while next_len > 0 {
            let (received, rest) = buf.split_at_mut(unsent.end);
            let unsent_data = &received[unsent.start..];
            let (packet, unsent_data) = unsent_data.split_at(unsent_data.len().min(send_ahead));
            if !send(&mut self.io, &mut self.timer, packet, timeout_ms).await? {
                return Ok(SpiOp::HostTimeout);
            }
            // The transfer is polled first, so it is already running in the
            // background when the CPU gets busy with the transport.
            let (transferred, sent) = join(
                self.hal.spi_transfer_in_place(&mut rest[..next_len]),
                send(&mut self.io, &mut self.timer, unsent_data, timeout_ms),
            )
            .await;
            if !sent? {
                return Ok(SpiOp::HostTimeout);
            }
            let is_first = unsent.end == 0;
            if transferred.is_err() {
                return Ok(if is_first {
                    SpiOp::Failed
                } else {
                    SpiOp::Truncated
                });
            }
            unsent = unsent.end..unsent.end + next_len;
            if is_first {
                // The last TX byte has already been clocked out, so it can be
                // overwritten with ACK to send ACK + read data as contiguous
                // writes.
                buf[write_len - 1] = S_ACK;
                unsent.start = write_len - 1;
            }
            next_len = (buf.len() - unsent.end).min(read_chunk);
        }
        Ok(SpiOp::Done(unsent))
    }

    /// Send `cmd` to the target and read a byte, until `(byte & mask) == value`.
    /// Returns `false` if that takes longer than `timeout_us` or a transfer
    /// fails. `buf` must have room for `cmd` and the byte.
    async fn spi_poll(
        &mut self,
        cmd: &[u8],
        mask: u8,
        value: u8,
        timeout_us: u32,
        buf: &mut [u8],
    ) -> bool {
        let buf = &mut buf[..=cmd.len()];
        let start = self.timer.now_us();
        loop {
            // Before the transfer, so that the last one starts after the
            // timeout.
            let expired = self.timer.now_us().wrapping_sub(start) >= timeout_us;
            buf[..cmd.len()].copy_from_slice(cmd);
            buf[cmd.len()] = 0;
            self.hal.spi_select(true);
            let result = self.hal.spi_transfer_in_place(buf).await;
            self.hal.spi_select(false);
            if result.is_err() {
                return false;
            }
            if buf[cmd.len()] & mask == value {
                return true;
            }
            if expired {
                return false;
            }
            // Short transfers may complete without ever waiting.
            yield_now().await;
        }
    }

    /// Fill `buf`. Returns `false` if no data arrives for `timeout_ms`; any
    /// received data restarts the timeout. `IO::read` must be cancel safe.
    async fn read_full(
        &mut self,
        buf: &mut [u8],
        timeout_ms: Option<u32>,
    ) -> Result<bool, Error<IO::Error>> {
        let mut filled = 0;
        while filled < buf.len() {
            let read = self.io.read(&mut buf[filled..]);
            let result = with_timeout(read, &mut self.timer, timeout_ms).await;
            match result {
                None => return Ok(false),
                Some(Ok(0)) => return Err(Error::UnexpectedEof),
                Some(Ok(n)) => filled += n,
                Some(Err(e)) => return Err(Error::Io(e)),
            }
        }
        Ok(true)
    }

    /// Serve serprog commands until the transport fails, or until the host has
    /// been silent for [`SessionParams::quiet_timeout_ms`] (`Ok`).
    ///
    /// A command whose arguments stop arriving is dropped without a response.
    /// The target is powered off when the transport fails, or when the host
    /// goes silent for [`IDLE_TIMEOUT_MS`].
    ///
    /// After `Ok`, a host that was silent for too long and lost the power of the
    /// target still gets its SPI operations rejected in the next session.
    ///
    /// # Errors
    ///
    /// The transport failed or reached the end of its input.
    pub async fn run(&mut self, params: SessionParams) -> Result<(), Error<IO::Error>> {
        self.params = params;
        let result = self.serve().await;
        if self.drivers_enabled {
            self.set_output_drivers(false).await;
        }
        if result.is_err() {
            self.idle_power_off = false;
        }
        result
    }

    async fn serve(&mut self) -> Result<(), Error<IO::Error>> {
        // A single buffer holds both phases of an SPI operation (write_len TX
        // bytes followed by read_len dummy/RX bytes), hence twice BUF_SIZE.
        let mut spi_buf: [u8; BUF_SIZE * 2] = [0; BUF_SIZE * 2];

        'session: loop {
            let mut cmd: [u8; 1] = [0];
            let timeout_ms = self.idle_timeout().or(self.params.quiet_timeout_ms);
            if !self.read_full(&mut cmd, timeout_ms).await? {
                if !self.drivers_enabled {
                    return Ok(());
                }
                self.power_off_idle().await;
                continue;
            }
            let mut resp: &[u8] = &[S_NAK]; // NAK by default

            match cmd[0] {
                S_CMD_NOP => {
                    // NOP, send back ACK
                    resp = &[S_ACK];
                }
                S_CMD_Q_IFACE => {
                    // Query programmer version. ACK + 16 bit version
                    resp = &[S_ACK, 0x01, 0x00]; // Version 1
                }
                S_CMD_Q_CMDS => {
                    // Query supported commands. ACK + 32 bytes of supported
                    // command flags, one bit per command
                    resp = &[
                        S_ACK, // ACK
                        0x3f, 0x01, 0x3F, 0x02, // CMDs 0x00-0x05, 0x08, 0x10 - 0x15, 0x19
                        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                        0x00, 0x00, 0x00, 0x00,
                    ];
                }
                S_CMD_Q_PGMNAME => {
                    // Query programmer name. ACK + 16 bytes, NULL-padded string
                    resp = &[
                        S_ACK, // ACK
                        b'e', b's', b'p', b'-', b's', b'e', b'r', b'p', b'r', b'o', b'g', 0x0, 0x0,
                        0x0, 0x0, 0x0,
                    ];
                }
                S_CMD_Q_SERBUF => {
                    // Query serial buffer size. ACK + 2 bytes size
                    resp = &RESP_Q_SERBUF;
                }
                S_CMD_Q_BUSTYPE => {
                    // Query supported bus types. ACK + 1 byte bus mask
                    resp = &[S_ACK, BUS_SPI]; // Only SPI
                }
                S_CMD_Q_WRNMAXLEN => {
                    // Query max write-n length, ACK + 3 bytes length
                    resp = &RESP_Q_WRNMAXLEN;
                }
                S_CMD_SYNCNOP => {
                    // Sync NOP. NAK + ACK
                    resp = &[S_NAK, S_ACK];
                }
                S_CMD_Q_RDNMAXLEN => {
                    // Query max read-n length, ACK + 3 bytes length
                    resp = &RESP_Q_RDNMAXLEN;
                }
                S_CMD_S_BUSTYPE => {
                    // Set bus type
                    // Argument: 8 bit bus mask
                    // Response: ACK if we support the requested bus, else NAK
                    let mut arg: [u8; 1] = [0];
                    if !self.read_args(&mut arg).await? {
                        continue 'session;
                    }

                    if arg[0] == BUS_SPI {
                        resp = &[S_ACK];
                    }
                }
                S_CMD_O_SPIOP => {
                    // Perform SPI operation
                    // Arguments: 3 bytes: write_len, 3 bytes: read_len, write_len bytes of data
                    // Response: ACK + read_len bytes of data
                    let mut arg: [u8; 6] = [0; 6];
                    if !self.read_args(&mut arg).await? {
                        continue 'session;
                    }
                    let write_len = u32::from_le_bytes([arg[0], arg[1], arg[2], 0]) as usize;
                    let read_len = u32::from_le_bytes([arg[3], arg[4], arg[5], 0]) as usize;

                    // write_len == 0 is rejected because the ACK placement
                    // below needs at least one TX byte (flashrom always sends
                    // at least the opcode).
                    //
                    // After an idle power-off the target can't answer, and the
                    // host has to learn that instead of reading garbage.
                    if write_len == 0
                        || write_len > BUF_SIZE
                        || read_len > BUF_SIZE
                        || self.idle_power_off
                    {
                        // Drain the payload the host has already committed to
                        // sending, or its bytes would be parsed as commands
                        // after the NAK.
                        let mut remaining = write_len;
                        while remaining > 0 {
                            let chunk = remaining.min(spi_buf.len());
                            if !self.read_args(&mut spi_buf[..chunk]).await? {
                                continue 'session;
                            }
                            remaining -= chunk;
                        }
                    } else {
                        if !self.read_args(&mut spi_buf[..write_len]).await? {
                            continue 'session;
                        }
                        // spi_buf is reused across commands, so clear the
                        // read-phase dummy TX bytes to avoid clocking out
                        // stale data from a previous transfer.
                        spi_buf[write_len..write_len + read_len].fill(0);
                        match self
                            .spi_op(&mut spi_buf[..write_len + read_len], write_len)
                            .await?
                        {
                            SpiOp::Done(unsent) => resp = &spi_buf[unsent],
                            SpiOp::Failed => {}
                            // It's too late for a NAK. End the response early:
                            // the host must not take garbage for flash data.
                            SpiOp::Truncated => resp = &[],
                            SpiOp::HostTimeout => {
                                self.power_off_idle().await;
                                continue 'session;
                            }
                        }
                    }
                }
                S_CMD_S_SPIFREQ => {
                    // Set SPI clock speed
                    // Arguments: 4 bytes: requested speed in Hz (little endian)
                    // Response: ACK + 4 bytes actual speed set (little
                    // endian), or NAK if the speed is 0 or setting it failed
                    let mut arg: [u8; 4] = [0; 4];
                    if !self.read_args(&mut arg).await? {
                        continue 'session;
                    }
                    let requested = u32::from_le_bytes(arg);

                    if requested != 0
                        && let Ok(actual) = self.hal.set_spi_frequency(requested)
                    {
                        spi_buf[0] = S_ACK;
                        spi_buf[1..5].copy_from_slice(&actual.to_le_bytes());
                        resp = &spi_buf[..5];
                    }
                }
                S_CMD_S_PINSTATE => {
                    // Enable chip drivers
                    // Argument: 8 bit, 0 - disable, otherwise enable
                    // Response: ACK
                    let mut arg: [u8; 1] = [0];
                    if !self.read_args(&mut arg).await? {
                        continue 'session;
                    }
                    self.set_output_drivers(arg[0] != 0).await;

                    resp = &[S_ACK];
                }
                S_CMD_O_SPIPOLL => {
                    // Repeat an SPI operation until the target is ready
                    // Arguments: 1 byte: write_len, write_len bytes of data,
                    // 1 byte: mask, 1 byte: value, 4 bytes: timeout in us
                    // Response: ACK once a byte read after the data matches:
                    // (byte & mask) == value, or NAK after the timeout
                    let mut len: [u8; 1] = [0];
                    if !self.read_args(&mut len).await? {
                        continue 'session;
                    }
                    let write_len = usize::from(len[0]);
                    let (args, poll_buf) = spi_buf.split_at_mut(BUF_SIZE);
                    let args = &mut args[..write_len + 6];
                    if !self.read_args(args).await? {
                        continue 'session;
                    }
                    let (cmd, params) = args.split_at(write_len);
                    let timeout_us =
                        u32::from_le_bytes([params[2], params[3], params[4], params[5]])
                            .min(MAX_POLL_US);

                    if write_len != 0
                        && !self.idle_power_off
                        && self
                            .spi_poll(cmd, params[0], params[1], timeout_us, poll_buf)
                            .await
                    {
                        resp = &[S_ACK];
                    }
                }
                _ => {
                    // Unknown command: NAK
                }
            }

            if !self.respond(resp).await? {
                self.power_off_idle().await;
            }
        }
    }
}

#[cfg(test)]
mod tests;
