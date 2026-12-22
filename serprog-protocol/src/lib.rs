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
    .await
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
            if a_out.is_some() && b_out.is_some() {
                return Poll::Ready(a_out.take().zip(b_out.take()).unwrap());
            }
            if b_out.is_none() {
                break;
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
    pub fn new(io: IO, hal: HAL, timer: T) -> Self {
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
    pub fn io_mut(&mut self) -> &mut IO {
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
        let buf = &mut buf[..cmd.len() + 1];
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
                    resp = &[
                        S_ACK,
                        (BUF_SIZE & 0xff) as u8,
                        ((BUF_SIZE >> 8) & 0xff) as u8,
                    ];
                }
                S_CMD_Q_BUSTYPE => {
                    // Query supported bus types. ACK + 1 byte bus mask
                    resp = &[S_ACK, BUS_SPI]; // Only SPI
                }
                S_CMD_Q_WRNMAXLEN => {
                    // Query max write-n length, ACK + 3 bytes length
                    resp = &[
                        S_ACK,
                        (REPORTED_MAX_WRITE_LEN & 0xff) as u8,
                        ((REPORTED_MAX_WRITE_LEN >> 8) & 0xff) as u8,
                        0x00,
                    ];
                }
                S_CMD_SYNCNOP => {
                    // Sync NOP. NAK + ACK
                    resp = &[S_NAK, S_ACK];
                }
                S_CMD_Q_RDNMAXLEN => {
                    // Query max read-n length, ACK + 3 bytes length
                    resp = &[
                        S_ACK,
                        (BUF_SIZE & 0xff) as u8,
                        ((BUF_SIZE >> 8) & 0xff) as u8,
                        0x00,
                    ];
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
mod tests {
    extern crate std;

    use core::task::{Context, Waker};

    use embedded_io_async::{ErrorKind, ErrorType};
    use std::vec;
    use std::vec::Vec;

    use super::*;

    const READ_CHUNK: usize = SessionParams::USB.read_chunk;

    /// The mocks below return `Poll::Pending` once per stall, so polling a few
    /// times with a no-op waker is enough to drive a session to completion.
    fn block_on<F: Future>(fut: F) -> F::Output {
        let mut cx = Context::from_waker(Waker::noop());
        let mut fut = pin!(fut);
        for _ in 0..100 {
            if let Poll::Ready(out) = fut.as_mut().poll(&mut cx) {
                return out;
            }
        }
        panic!("mock future is stuck");
    }

    #[derive(Debug)]
    struct MockIoError;

    impl core::fmt::Display for MockIoError {
        fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
            write!(f, "mock io error")
        }
    }

    impl core::error::Error for MockIoError {}

    impl embedded_io_async::Error for MockIoError {
        fn kind(&self) -> ErrorKind {
            ErrorKind::Other
        }
    }

    /// Feeds a scripted byte sequence to `SerProg` and captures its output.
    /// Once the script is exhausted, `read` reports EOF (`Ok(0)`), which ends
    /// the session with `Error::UnexpectedEof`.
    struct MockIo {
        input: Vec<u8>,
        pos: usize,
        /// Input positions, in ascending order, where the host goes silent:
        /// the first read there is pending.
        stalls: Vec<usize>,
        /// The host stops reading after this many bytes: the next write is
        /// pending once.
        write_stall: Option<usize>,
        /// The most bytes a single read or write transfers.
        max_chunk: usize,
        /// Fail with an I/O error instead of EOF at the end of the input.
        fail_at_end: bool,
        output: Vec<u8>,
    }

    impl MockIo {
        fn new(input: &[u8]) -> Self {
            Self {
                input: input.to_vec(),
                pos: 0,
                stalls: Vec::new(),
                write_stall: None,
                max_chunk: usize::MAX,
                fail_at_end: false,
                output: Vec::new(),
            }
        }
    }

    async fn pending_once() {
        let mut stalled = true;
        poll_fn(|_| {
            if core::mem::take(&mut stalled) {
                Poll::Pending
            } else {
                Poll::Ready(())
            }
        })
        .await
    }

    impl ErrorType for MockIo {
        type Error = MockIoError;
    }

    impl Read for MockIo {
        async fn read(&mut self, buf: &mut [u8]) -> Result<usize, MockIoError> {
            if self.stalls.first() == Some(&self.pos) {
                self.stalls.remove(0);
                pending_once().await;
            }
            let end = self.stalls.first().copied().unwrap_or(self.input.len());
            if self.fail_at_end && self.pos == self.input.len() {
                return Err(MockIoError);
            }
            let n = buf.len().min(end - self.pos).min(self.max_chunk);
            buf[..n].copy_from_slice(&self.input[self.pos..self.pos + n]);
            self.pos += n;
            Ok(n)
        }
    }

    impl Write for MockIo {
        async fn write(&mut self, buf: &[u8]) -> Result<usize, MockIoError> {
            if self.write_stall.is_some_and(|pos| self.output.len() >= pos) {
                self.write_stall = None;
                pending_once().await;
            }
            let n = buf.len().min(self.max_chunk);
            self.output.extend_from_slice(&buf[..n]);
            Ok(n)
        }

        async fn flush(&mut self) -> Result<(), MockIoError> {
            Ok(())
        }
    }

    struct MockHal {
        freq_result: Result<u32, HalError>,
        freq_requests: Vec<u32>,
        spi_result: Result<(), HalError>,
        /// RX bytes an SPI operation overwrites the buffer with; positions past
        /// the end are filled with 0xEE so stale-buffer reuse is detectable.
        spi_rx: Vec<u8>,
        /// Replaces `spi_rx` after this many SPI operations.
        spi_rx_after: Option<(usize, Vec<u8>)>,
        /// TX contents of each SPI operation (from select to deselect),
        /// captured before the RX overwrite.
        spi_tx_log: Vec<Vec<u8>>,
        /// Length of each transfer.
        spi_transfers: Vec<usize>,
        /// Index of a transfer that fails.
        spi_fail_at: Option<usize>,
        selected: bool,
        driver_calls: Vec<bool>,
        /// Copied from [`MockTimer`] at the end of [`run_stalling_session`].
        delays: Vec<u32>,
    }

    #[derive(Default)]
    struct MockTimer {
        /// Delays that were actually waited for.
        delays: Vec<u32>,
        now_us: u32,
    }

    impl Timer for MockTimer {
        async fn delay_ms(&mut self, ms: u32) {
            self.delays.push(ms);
        }

        /// Every look at the clock takes 10 us.
        fn now_us(&mut self) -> u32 {
            self.now_us = self.now_us.wrapping_add(10);
            self.now_us
        }
    }

    impl Default for MockHal {
        fn default() -> Self {
            Self {
                freq_result: Ok(0),
                freq_requests: Vec::new(),
                spi_result: Ok(()),
                spi_rx: Vec::new(),
                spi_rx_after: None,
                spi_tx_log: Vec::new(),
                spi_transfers: Vec::new(),
                spi_fail_at: None,
                selected: false,
                driver_calls: Vec::new(),
                delays: Vec::new(),
            }
        }
    }

    impl ProgrammerHal for MockHal {
        fn spi_select(&mut self, select: bool) {
            assert_ne!(self.selected, select);
            self.selected = select;
            if select {
                if let Some((_, rx)) = self
                    .spi_rx_after
                    .take_if(|(count, _)| *count == self.spi_tx_log.len())
                {
                    self.spi_rx = rx;
                }
                self.spi_tx_log.push(Vec::new());
            }
        }

        async fn spi_transfer_in_place(&mut self, buf: &mut [u8]) -> Result<(), HalError> {
            assert!(self.selected);
            let tx = self.spi_tx_log.last_mut().unwrap();
            let start = tx.len();
            tx.extend_from_slice(buf);
            self.spi_transfers.push(buf.len());
            self.spi_result?;
            if self.spi_fail_at == Some(self.spi_transfers.len() - 1) {
                return Err(HalError);
            }
            for (i, byte) in buf.iter_mut().enumerate() {
                *byte = self.spi_rx.get(start + i).copied().unwrap_or(0xEE);
            }
            Ok(())
        }

        fn set_spi_frequency(&mut self, hz: u32) -> Result<u32, HalError> {
            self.freq_requests.push(hz);
            self.freq_result
        }

        async fn set_output_drivers(&mut self, enable: bool) {
            self.driver_calls.push(enable);
        }
    }

    fn run_session(input: &[u8], hal: MockHal) -> (Vec<u8>, MockHal) {
        run_stalling_session(input, &[], hal)
    }

    fn run_stalling_session(input: &[u8], stalls: &[usize], hal: MockHal) -> (Vec<u8>, MockHal) {
        let mut io = MockIo::new(input);
        io.stalls = stalls.to_vec();
        let mut prog = SerProg::new(io, hal, MockTimer::default());
        let err = block_on(prog.run(SessionParams::USB)).unwrap_err();
        assert!(matches!(err, Error::UnexpectedEof));
        assert!(!prog.hal.selected);
        prog.hal.delays = prog.timer.delays;
        (prog.io.output, prog.hal)
    }

    #[test]
    fn nop_acks() {
        let (out, _) = run_session(&[S_CMD_NOP], MockHal::default());
        assert_eq!(out, [S_ACK]);
    }

    #[test]
    fn sync_nop() {
        let (out, _) = run_session(&[S_CMD_SYNCNOP], MockHal::default());
        assert_eq!(out, [S_NAK, S_ACK]);
    }

    #[test]
    fn unknown_command_naks() {
        let (out, _) = run_session(&[0xFF], MockHal::default());
        assert_eq!(out, [S_NAK]);
    }

    #[test]
    fn query_iface() {
        let (out, _) = run_session(&[S_CMD_Q_IFACE], MockHal::default());
        assert_eq!(out, [S_ACK, 0x01, 0x00]);
    }

    #[test]
    fn query_cmds_bitmask() {
        let (out, _) = run_session(&[S_CMD_Q_CMDS], MockHal::default());
        assert_eq!(out.len(), 33);
        assert_eq!(out[0], S_ACK);
        // CMDs 0x00-0x05, 0x08, 0x10-0x15, 0x19
        assert_eq!(out[1], 0x3F);
        assert_eq!(out[2], 0x01);
        assert_eq!(out[3], 0x3F);
        assert_eq!(out[4], 0x02);
        assert!(out[5..].iter().all(|&b| b == 0));
    }

    #[test]
    fn query_pgmname() {
        let (out, _) = run_session(&[S_CMD_Q_PGMNAME], MockHal::default());
        assert_eq!(out.len(), 17);
        assert_eq!(out[0], S_ACK);
        assert_eq!(&out[1..12], b"esp-serprog");
        assert!(out[12..].iter().all(|&b| b == 0));
    }

    #[test]
    fn query_serbuf_and_max_lengths() {
        let (out, _) = run_session(
            &[S_CMD_Q_SERBUF, S_CMD_Q_WRNMAXLEN, S_CMD_Q_RDNMAXLEN],
            MockHal::default(),
        );
        let lo = (BUF_SIZE & 0xff) as u8;
        let hi = ((BUF_SIZE >> 8) & 0xff) as u8;
        assert_eq!(out[..3], [S_ACK, lo, hi]);
        assert_eq!(out[3..7], [S_ACK, 0xFB, 0x0F, 0x00]); // 4091
        assert_eq!(out[7..], [S_ACK, lo, hi, 0x00]);
    }

    #[test]
    fn spiop_accepts_reported_max_write_plus_opcode_and_address() {
        let len = REPORTED_MAX_WRITE_LEN + 5;
        let mut input = vec![S_CMD_O_SPIOP];
        input.extend_from_slice(&(len as u32).to_le_bytes()[..3]);
        input.extend_from_slice(&[0, 0, 0]);
        input.extend_from_slice(&vec![0xAB; len]);
        let (out, hal) = run_session(&input, MockHal::default());
        assert_eq!(out, [S_ACK]);
        assert_eq!(hal.spi_tx_log, [vec![0xAB; len]]);
    }

    #[test]
    fn query_bustype() {
        let (out, _) = run_session(&[S_CMD_Q_BUSTYPE], MockHal::default());
        assert_eq!(out, [S_ACK, BUS_SPI]);
    }

    #[test]
    fn set_bustype_accepts_spi_only() {
        let (out, _) = run_session(
            &[S_CMD_S_BUSTYPE, BUS_SPI, S_CMD_S_BUSTYPE, 0x01],
            MockHal::default(),
        );
        assert_eq!(out, [S_ACK, S_NAK]);
    }

    #[test]
    fn spiop_roundtrip() {
        let hal = MockHal {
            spi_rx: vec![0x00, 0x00, 0xAA, 0xBB],
            ..MockHal::default()
        };
        // write_len = 2, read_len = 2, payload [0x9F, 0x55]
        let (out, hal) = run_session(&[S_CMD_O_SPIOP, 2, 0, 0, 2, 0, 0, 0x9F, 0x55], hal);
        assert_eq!(hal.spi_tx_log, [vec![0x9F, 0x55, 0x00, 0x00]]);
        assert_eq!(out, [S_ACK, 0xAA, 0xBB]);
    }

    #[test]
    fn spiop_clears_stale_dummy_bytes() {
        // First op leaves 0xEE RX garbage in the buffer; the second op's
        // read-phase dummy TX bytes must still be zero.
        let mut input = vec![S_CMD_O_SPIOP, 4, 0, 0, 0, 0, 0, 1, 2, 3, 4];
        input.extend_from_slice(&[S_CMD_O_SPIOP, 1, 0, 0, 3, 0, 0, 0x0B]);
        let (out, hal) = run_session(&input, MockHal::default());
        assert_eq!(hal.spi_tx_log[0], [1, 2, 3, 4]);
        assert_eq!(hal.spi_tx_log[1], [0x0B, 0, 0, 0]);
        assert_eq!(out, [S_ACK, S_ACK, 0xEE, 0xEE, 0xEE]);
    }

    #[test]
    fn spiop_zero_write_len_naks() {
        let (out, hal) = run_session(&[S_CMD_O_SPIOP, 0, 0, 0, 1, 0, 0], MockHal::default());
        assert_eq!(out, [S_NAK]);
        assert!(hal.spi_tx_log.is_empty());
    }

    #[test]
    fn spiop_oversize_write_drains_payload() {
        // write_len = BUF_SIZE + 1: the payload must be drained so the
        // following command still parses.
        let len = BUF_SIZE + 1;
        let mut input = vec![
            S_CMD_O_SPIOP,
            (len & 0xff) as u8,
            ((len >> 8) & 0xff) as u8,
            0,
            0,
            0,
            0,
        ];
        input.extend_from_slice(&vec![0xAB; len]);
        input.push(S_CMD_NOP);
        let (out, hal) = run_session(&input, MockHal::default());
        assert_eq!(out, [S_NAK, S_ACK]);
        assert!(hal.spi_tx_log.is_empty());
    }

    #[test]
    fn spiop_oversize_read_drains_payload() {
        let len = BUF_SIZE + 1;
        let input = [
            S_CMD_O_SPIOP,
            1,
            0,
            0,
            (len & 0xff) as u8,
            ((len >> 8) & 0xff) as u8,
            0,
            0x9F,
            S_CMD_NOP,
        ];
        let (out, hal) = run_session(&input, MockHal::default());
        assert_eq!(out, [S_NAK, S_ACK]);
        assert!(hal.spi_tx_log.is_empty());
    }

    #[test]
    fn spiop_spi_error_naks() {
        let hal = MockHal {
            spi_result: Err(HalError),
            ..MockHal::default()
        };
        let (out, _) = run_session(&[S_CMD_O_SPIOP, 1, 0, 0, 1, 0, 0, 0x9F], hal);
        assert_eq!(out, [S_NAK]);
    }

    /// A 4-byte READ command of `read_len` bytes, and what the target answers.
    fn long_read(read_len: usize) -> (Vec<u8>, Vec<u8>) {
        let mut input = vec![S_CMD_O_SPIOP, 4, 0, 0];
        input.extend_from_slice(&(read_len as u32).to_le_bytes()[..3]);
        input.extend_from_slice(&[0x03, 0x12, 0x34, 0x56]);
        // The period is not a divisor of the chunk size, so that swapped or
        // repeated chunks are noticed.
        let rx = (0..4 + read_len).map(|i| (i % 251) as u8).collect();
        (input, rx)
    }

    #[test]
    fn long_read_is_split_into_chunks() {
        for (read_len, transfers) in [
            (READ_CHUNK - 1, vec![READ_CHUNK + 3]),
            (READ_CHUNK, vec![READ_CHUNK + 3, 1]),
            (2 * READ_CHUNK - 1, vec![READ_CHUNK + 3, READ_CHUNK]),
            (2 * READ_CHUNK, vec![READ_CHUNK + 3, READ_CHUNK, 1]),
        ] {
            let (input, spi_rx) = long_read(read_len);
            let hal = MockHal {
                spi_rx: spi_rx.clone(),
                ..MockHal::default()
            };
            let (out, hal) = run_session(&input, hal);
            assert_eq!(hal.spi_transfers, transfers);
            assert_eq!(out[0], S_ACK);
            assert_eq!(out[1..], spi_rx[4..]);
        }
    }

    #[test]
    fn longest_read_is_a_single_spi_operation() {
        let (mut input, spi_rx) = long_read(BUF_SIZE);
        input.push(S_CMD_SYNCNOP);
        let mut expected = vec![S_ACK];
        expected.extend_from_slice(&spi_rx[4..]);
        expected.extend([S_NAK, S_ACK]);
        for max_chunk in [1, 63, 64, usize::MAX] {
            let mut io = MockIo::new(&input);
            io.max_chunk = max_chunk;
            let hal = MockHal {
                spi_rx: spi_rx.clone(),
                ..MockHal::default()
            };
            let mut prog = SerProg::new(io, hal, MockTimer::default());
            block_on(prog.run(SessionParams::USB)).unwrap_err();
            assert_eq!(prog.io.output, expected);
            let mut tx = vec![0x03, 0x12, 0x34, 0x56];
            tx.resize(4 + BUF_SIZE, 0);
            assert_eq!(prog.hal.spi_tx_log, [tx]);
            assert!(!prog.hal.selected);
        }
    }

    #[test]
    fn spi_error_in_long_read_truncates_the_response() {
        let (mut input, spi_rx) = long_read(BUF_SIZE);
        input.push(S_CMD_SYNCNOP);
        let hal = MockHal {
            spi_rx: spi_rx.clone(),
            spi_fail_at: Some(2),
            ..MockHal::default()
        };
        let (out, hal) = run_session(&input, hal);
        // Only what was received before the error, then the next command.
        let mut expected = vec![S_ACK];
        expected.extend_from_slice(&spi_rx[4..][..2 * READ_CHUNK - 1]);
        expected.extend([S_NAK, S_ACK]);
        assert_eq!(out, expected);
        assert_eq!(hal.spi_transfers.len(), 3);
    }

    #[test]
    fn unread_long_response_powers_off_the_target() {
        let (read, _) = long_read(BUF_SIZE);
        let mut input = vec![S_CMD_S_PINSTATE, 1];
        input.extend(read);
        input.push(S_CMD_SYNCNOP);
        let mut io = MockIo::new(&input);
        // In the middle of the response, after the ACK for S_PINSTATE.
        io.write_stall = Some(1 + READ_CHUNK);
        let mut prog = SerProg::new(io, MockHal::default(), MockTimer::default());
        block_on(prog.run(SessionParams::USB)).unwrap_err();
        assert_eq!(prog.io.output.len(), 1 + READ_CHUNK + 2);
        assert!(prog.io.output.ends_with(&[S_NAK, S_ACK]));
        assert_eq!(prog.timer.delays, [IDLE_TIMEOUT_MS]);
        assert_eq!(prog.hal.driver_calls, [true, false]);
        assert!(!prog.hal.selected);
    }

    #[test]
    fn spifreq_reports_actual_frequency() {
        let hal = MockHal {
            freq_result: Ok(984_615),
            ..MockHal::default()
        };
        let mut input = vec![S_CMD_S_SPIFREQ];
        input.extend_from_slice(&1_000_000u32.to_le_bytes());
        let (out, hal) = run_session(&input, hal);
        let mut expected = vec![S_ACK];
        expected.extend_from_slice(&984_615u32.to_le_bytes());
        assert_eq!(out, expected);
        assert_eq!(hal.freq_requests, [1_000_000]);
    }

    #[test]
    fn spifreq_zero_naks() {
        let (out, hal) = run_session(&[S_CMD_S_SPIFREQ, 0, 0, 0, 0], MockHal::default());
        assert_eq!(out, [S_NAK]);
        assert!(hal.freq_requests.is_empty());
    }

    #[test]
    fn spifreq_hal_error_naks() {
        let hal = MockHal {
            freq_result: Err(HalError),
            ..MockHal::default()
        };
        let mut input = vec![S_CMD_S_SPIFREQ];
        input.extend_from_slice(&50_000u32.to_le_bytes());
        let (out, hal) = run_session(&input, hal);
        assert_eq!(out, [S_NAK]);
        assert_eq!(hal.freq_requests, [50_000]);
    }

    #[test]
    fn pinstate_toggles_drivers() {
        let (out, hal) = run_session(
            &[S_CMD_S_PINSTATE, 0x01, S_CMD_S_PINSTATE, 0x00],
            MockHal::default(),
        );
        assert_eq!(out, [S_ACK, S_ACK]);
        assert_eq!(hal.driver_calls, [true, false]);
    }

    #[test]
    fn stall_inside_command_drops_it() {
        let truncated: [&[u8]; 8] = [
            &[S_CMD_S_BUSTYPE],
            &[S_CMD_S_PINSTATE],
            &[S_CMD_S_SPIFREQ],
            &[S_CMD_S_SPIFREQ, 0x40, 0x42],
            &[S_CMD_O_SPIOP],
            &[S_CMD_O_SPIOP, 4, 0, 0],
            &[S_CMD_O_SPIOP, 4, 0, 0, 0, 0, 0, 0x02, 0x00],
            // Oversize write: stalls while draining the payload.
            &[S_CMD_O_SPIOP, 0, 0, 1, 0, 0, 0, 0x02, 0x00],
        ];
        for command in truncated {
            let mut input = command.to_vec();
            input.push(S_CMD_SYNCNOP);
            let (out, hal) = run_stalling_session(&input, &[command.len()], MockHal::default());
            assert_eq!(out, [S_NAK, S_ACK], "{command:?}");
            assert_eq!(hal.delays, [COMMAND_TIMEOUT_MS], "{command:?}");
            assert!(hal.spi_tx_log.is_empty());
            assert!(hal.freq_requests.is_empty());
            assert!(hal.driver_calls.is_empty());
        }
    }

    #[test]
    fn flashrom_sync_recovers_after_aborted_command() {
        // An SPI op that lost its payload, 8 NOPs of the next flashrom run,
        // a pause, then its SYNCNOP.
        let mut input = vec![S_CMD_O_SPIOP, 0, 0x10, 0, 0, 0, 0];
        input.extend([S_CMD_NOP; 8]);
        let pause = input.len();
        input.push(S_CMD_SYNCNOP);
        let (out, _) = run_stalling_session(&input, &[pause], MockHal::default());
        assert_eq!(out, [S_NAK, S_ACK]);
    }

    #[test]
    fn stall_between_commands_does_not_time_out() {
        let input = [S_CMD_NOP, S_CMD_SYNCNOP];
        let (out, hal) = run_stalling_session(&input, &[0, 1], MockHal::default());
        assert_eq!(out, [S_ACK, S_NAK, S_ACK]);
        assert!(hal.delays.is_empty());
    }

    /// RDID, reading 3 bytes.
    const RDID: [u8; 8] = [S_CMD_O_SPIOP, 1, 0, 0, 3, 0, 0, 0x9F];

    #[test]
    fn idle_host_powers_off_the_target() {
        let mut input = vec![S_CMD_S_PINSTATE, 1];
        input.extend(RDID); // answered with a NAK
        input.push(S_CMD_NOP);
        input.extend([S_CMD_S_PINSTATE, 1]);
        input.extend(RDID); // works again
        let hal = MockHal {
            spi_rx: vec![0, 0xEF, 0x60, 0x18],
            ..MockHal::default()
        };
        let (out, hal) = run_stalling_session(&input, &[2], hal);
        assert_eq!(out, [S_ACK, S_NAK, S_ACK, S_ACK, S_ACK, 0xEF, 0x60, 0x18]);
        assert_eq!(hal.delays, [IDLE_TIMEOUT_MS]);
        assert_eq!(hal.driver_calls, [true, false, true, false]);
        assert_eq!(hal.spi_tx_log.len(), 1);
    }

    #[test]
    fn unread_response_powers_off_the_target() {
        let mut io = MockIo::new(&[S_CMD_S_PINSTATE, 1, S_CMD_SYNCNOP]);
        io.write_stall = Some(0);
        let mut prog = SerProg::new(io, MockHal::default(), MockTimer::default());
        block_on(prog.run(SessionParams::USB)).unwrap_err();
        // The unread ACK is dropped, the next command is answered.
        assert_eq!(prog.io.output, [S_NAK, S_ACK]);
        assert_eq!(prog.timer.delays, [IDLE_TIMEOUT_MS]);
        assert_eq!(prog.hal.driver_calls, [true, false]);
    }

    #[test]
    fn transport_error_powers_off_the_target() {
        let (_, hal) = run_session(&[S_CMD_S_PINSTATE, 1], MockHal::default());
        assert_eq!(hal.driver_calls, [true, false]);
        assert!(hal.delays.is_empty());
    }

    #[test]
    fn io_error_ends_the_session() {
        let mut io = MockIo::new(&[S_CMD_S_PINSTATE, 1, S_CMD_O_SPIOP, 4, 0]);
        io.fail_at_end = true;
        let mut prog = SerProg::new(io, MockHal::default(), MockTimer::default());
        let err = block_on(prog.run(SessionParams::USB)).unwrap_err();
        assert!(matches!(err, Error::Io(MockIoError)));
        assert_eq!(prog.io.output, [S_ACK]);
        assert_eq!(prog.hal.driver_calls, [true, false]);
    }

    #[test]
    fn short_reads_and_writes() {
        // The USB FIFO transfers at most 64 bytes at a time.
        let payload: Vec<u8> = (0..300u32).map(|i| i as u8).collect();
        let mut input = vec![S_CMD_S_SPIFREQ, 0x40, 0x42, 0x0F, 0x00];
        input.extend([S_CMD_O_SPIOP, 0x2C, 0x01, 0, 0xC8, 0, 0]); // write 300, read 200
        input.extend(&payload);
        input.push(S_CMD_SYNCNOP);

        for max_chunk in 1..=64 {
            let mut io = MockIo::new(&input);
            io.max_chunk = max_chunk;
            let hal = MockHal {
                freq_result: Ok(1_000_000),
                spi_rx: (0..500u32).map(|i| (i / 3) as u8).collect(),
                ..MockHal::default()
            };
            let mut prog = SerProg::new(io, hal, MockTimer::default());
            block_on(prog.run(SessionParams::USB)).unwrap_err();

            let mut expected = vec![S_ACK, 0x40, 0x42, 0x0F, 0x00, S_ACK];
            expected.extend((300..500u32).map(|i| (i / 3) as u8));
            expected.extend([S_NAK, S_ACK]);
            assert_eq!(prog.io.output, expected, "chunk {max_chunk}");
            assert_eq!(prog.hal.freq_requests, [1_000_000]);
            assert_eq!(prog.hal.spi_tx_log[0][..300], payload);
            assert!(prog.timer.delays.is_empty());
        }
    }

    #[test]
    fn quiet_host_ends_the_session() {
        let params = SessionParams {
            quiet_timeout_ms: Some(2_000),
            ..SessionParams::USB
        };
        let mut input = vec![S_CMD_S_PINSTATE, 1];
        input.extend(RDID);
        let mut io = MockIo::new(&input);
        io.stalls = vec![2, 2];
        let mut prog = SerProg::new(io, MockHal::default(), MockTimer::default());
        block_on(prog.run(params)).unwrap();
        // The target is powered off first, after the longer timeout.
        assert_eq!(prog.timer.delays, [IDLE_TIMEOUT_MS, 2_000]);
        assert_eq!(prog.hal.driver_calls, [true, false]);

        // The host must still learn that in the next session.
        block_on(prog.run(params)).unwrap_err();
        assert_eq!(prog.io.output, [S_ACK, S_NAK]);
        assert!(prog.hal.spi_tx_log.is_empty());
    }

    #[test]
    fn tcp_reads_are_split_into_segments() {
        let (input, spi_rx) = long_read(BUF_SIZE);
        let hal = MockHal {
            spi_rx: spi_rx.clone(),
            ..MockHal::default()
        };
        let mut prog = SerProg::new(MockIo::new(&input), hal, MockTimer::default());
        block_on(prog.run(SessionParams::tcp(1452))).unwrap_err();
        assert_eq!(prog.hal.spi_transfers, [1455, 1452, 1193]);
        assert_eq!(prog.io.output[0], S_ACK);
        assert_eq!(prog.io.output[1..], spi_rx[4..]);
    }

    /// Wait for the WIP bit of the status register to clear.
    fn poll_wip(timeout_us: u32) -> Vec<u8> {
        let mut input = vec![S_CMD_O_SPIPOLL, 1, 0x05, 0x01, 0x00];
        input.extend(timeout_us.to_le_bytes());
        input
    }

    #[test]
    fn spipoll_waits_for_the_target() {
        let mut input = poll_wip(1_000);
        input.push(S_CMD_SYNCNOP);
        let hal = MockHal {
            spi_rx: vec![0x00, 0x03],
            // Busy for 3 polls. Only the WIP bit counts.
            spi_rx_after: Some((3, vec![0x00, 0x02])),
            ..MockHal::default()
        };
        let (out, hal) = run_session(&input, hal);
        assert_eq!(out, [S_ACK, S_NAK, S_ACK]);
        assert_eq!(hal.spi_tx_log, vec![vec![0x05, 0x00]; 4]);
    }

    #[test]
    fn spipoll_times_out() {
        for (timeout_us, polls) in [(0, 1), (100, 10)] {
            let mut input = poll_wip(timeout_us);
            input.push(S_CMD_SYNCNOP);
            let hal = MockHal {
                spi_rx: vec![0x00, 0x03],
                ..MockHal::default()
            };
            let (out, hal) = run_session(&input, hal);
            assert_eq!(out, [S_NAK, S_NAK, S_ACK]);
            assert_eq!(hal.spi_tx_log.len(), polls);
        }
    }

    #[test]
    fn spipoll_naks_without_a_command() {
        let input = [S_CMD_O_SPIPOLL, 0, 0x01, 0x00, 0, 0, 0, 0, S_CMD_SYNCNOP];
        let (out, hal) = run_session(&input, MockHal::default());
        assert_eq!(out, [S_NAK, S_NAK, S_ACK]);
        assert!(hal.spi_tx_log.is_empty());
    }

    #[test]
    fn spipoll_spi_error_naks() {
        let hal = MockHal {
            spi_result: Err(HalError),
            ..MockHal::default()
        };
        let (out, _) = run_session(&poll_wip(1_000), hal);
        assert_eq!(out, [S_NAK]);
    }

    #[test]
    fn spipoll_naks_after_idle_power_off() {
        let mut input = vec![S_CMD_S_PINSTATE, 1];
        input.extend(poll_wip(1_000));
        let (out, hal) = run_stalling_session(&input, &[2], MockHal::default());
        assert_eq!(out, [S_ACK, S_NAK]);
        assert!(hal.spi_tx_log.is_empty());
    }
}
