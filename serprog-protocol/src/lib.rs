//! Implementation of the flashrom `serprog` protocol, generic over the
//! transport (`embedded_io_async::Read + Write`) and the programmer hardware
//! ([`ProgrammerHal`]), so the protocol logic can be unit-tested on the host.

#![no_std]

pub mod spi_clock;

use core::convert::Infallible;

use embedded_io_async::{Read, ReadExactError, Write};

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

pub const S_ACK: u8 = 0x06;
pub const S_NAK: u8 = 0x15;

/// Bus type bit for SPI in `Q_BUSTYPE`/`S_BUSTYPE` masks.
pub const BUS_SPI: u8 = 1 << 3;

/// Maximum write/read length of a single SPI operation.
pub const BUF_SIZE: usize = 4096;

/// Error from a [`ProgrammerHal`] operation; reported to the host as a NAK.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HalError;

/// Board-specific operations behind the serprog protocol.
#[allow(async_fn_in_trait)]
pub trait ProgrammerHal {
    /// Full-duplex SPI transfer, in place.
    async fn spi_transfer_in_place(&mut self, buf: &mut [u8]) -> Result<(), HalError>;

    /// Set the fastest SPI clock not exceeding `hz`, or the slowest supported
    /// one if there is none (see [`spi_clock`]); returns the actual frequency
    /// in Hz.
    fn set_spi_frequency(&mut self, hz: u32) -> Result<u32, HalError>;

    /// Enable/disable target power and bus buffers, including any settle
    /// delay the hardware needs.
    async fn set_output_drivers(&mut self, enable: bool);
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

impl<E> From<ReadExactError<E>> for Error<E> {
    fn from(err: ReadExactError<E>) -> Self {
        match err {
            ReadExactError::UnexpectedEof => Error::UnexpectedEof,
            ReadExactError::Other(e) => Error::Io(e),
        }
    }
}

pub struct SerProg<IO, HAL> {
    io: IO,
    hal: HAL,
}

impl<IO, HAL> SerProg<IO, HAL>
where
    IO: Read + Write,
    HAL: ProgrammerHal,
{
    pub fn new(io: IO, hal: HAL) -> Self {
        Self { io, hal }
    }

    /// Serve serprog commands until the transport fails.
    pub async fn run(&mut self) -> Result<Infallible, Error<IO::Error>> {
        // A single buffer holds both phases of an SPI operation (write_len TX
        // bytes followed by read_len dummy/RX bytes), hence twice BUF_SIZE.
        let mut spi_buf: [u8; BUF_SIZE * 2] = [0; BUF_SIZE * 2];

        loop {
            let mut cmd: [u8; 1] = [0];
            self.io.read_exact(&mut cmd).await?;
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
                        0x3f, 0x01, 0x3F, 0x00, // CMDs 0x00-0x05, 0x08, 0x10 - 0x15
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
                        (BUF_SIZE & 0xff) as u8,
                        ((BUF_SIZE >> 8) & 0xff) as u8,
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
                    self.io.read_exact(&mut arg).await?;

                    if arg[0] == BUS_SPI {
                        resp = &[S_ACK];
                    }
                }
                S_CMD_O_SPIOP => {
                    // Perform SPI operation
                    // Arguments: 3 bytes: write_len, 3 bytes: read_len, write_len bytes of data
                    // Response: ACK + read_len bytes of data
                    let mut arg: [u8; 6] = [0; 6];
                    self.io.read_exact(&mut arg).await?;
                    let write_len = u32::from_le_bytes([arg[0], arg[1], arg[2], 0]) as usize;
                    let read_len = u32::from_le_bytes([arg[3], arg[4], arg[5], 0]) as usize;

                    // write_len == 0 is rejected because the ACK placement
                    // below needs at least one TX byte (flashrom always sends
                    // at least the opcode).
                    if write_len == 0 || write_len > BUF_SIZE || read_len > BUF_SIZE {
                        // Drain the payload the host has already committed to
                        // sending, or its bytes would be parsed as commands
                        // after the NAK.
                        let mut remaining = write_len;
                        while remaining > 0 {
                            let chunk = remaining.min(spi_buf.len());
                            self.io.read_exact(&mut spi_buf[..chunk]).await?;
                            remaining -= chunk;
                        }
                    } else {
                        self.io.read_exact(&mut spi_buf[..write_len]).await?;
                        // spi_buf is reused across commands, so clear the
                        // read-phase dummy TX bytes to avoid clocking out
                        // stale data from a previous transfer.
                        spi_buf[write_len..write_len + read_len].fill(0);
                        if self
                            .hal
                            .spi_transfer_in_place(&mut spi_buf[..write_len + read_len])
                            .await
                            .is_ok()
                        {
                            // The last TX byte has already been clocked out,
                            // so it can be overwritten with ACK to send
                            // ACK + read data as a single contiguous write.
                            spi_buf[write_len - 1] = S_ACK;
                            resp = &spi_buf[write_len - 1..write_len + read_len];
                        }
                    }
                }
                S_CMD_S_SPIFREQ => {
                    // Set SPI clock speed
                    // Arguments: 4 bytes: requested speed in Hz (little endian)
                    // Response: ACK + 4 bytes actual speed set (little
                    // endian), or NAK if the speed is 0 or setting it failed
                    let mut arg: [u8; 4] = [0; 4];
                    self.io.read_exact(&mut arg).await?;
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
                    self.io.read_exact(&mut arg).await?;
                    self.hal.set_output_drivers(arg[0] != 0).await;

                    resp = &[S_ACK];
                }
                _ => {
                    // Unknown command: NAK
                }
            }

            self.io.write_all(resp).await.map_err(Error::Io)?;
            self.io.flush().await.map_err(Error::Io)?;
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use core::future::Future;
    use core::pin::pin;
    use core::task::{Context, Poll, Waker};

    use embedded_io_async::{ErrorKind, ErrorType};
    use std::vec;
    use std::vec::Vec;

    use super::*;

    /// The mocks below never return `Poll::Pending`, so a single poll with a
    /// no-op waker is enough to drive a session to completion.
    fn block_on<F: Future>(fut: F) -> F::Output {
        let mut cx = Context::from_waker(Waker::noop());
        match pin!(fut).poll(&mut cx) {
            Poll::Ready(out) => out,
            Poll::Pending => panic!("mock future should never be pending"),
        }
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
        output: Vec<u8>,
    }

    impl MockIo {
        fn new(input: &[u8]) -> Self {
            Self {
                input: input.to_vec(),
                pos: 0,
                output: Vec::new(),
            }
        }
    }

    impl ErrorType for MockIo {
        type Error = MockIoError;
    }

    impl Read for MockIo {
        async fn read(&mut self, buf: &mut [u8]) -> Result<usize, MockIoError> {
            let n = buf.len().min(self.input.len() - self.pos);
            buf[..n].copy_from_slice(&self.input[self.pos..self.pos + n]);
            self.pos += n;
            Ok(n)
        }
    }

    impl Write for MockIo {
        async fn write(&mut self, buf: &[u8]) -> Result<usize, MockIoError> {
            self.output.extend_from_slice(buf);
            Ok(buf.len())
        }

        async fn flush(&mut self) -> Result<(), MockIoError> {
            Ok(())
        }
    }

    struct MockHal {
        freq_result: Result<u32, HalError>,
        freq_requests: Vec<u32>,
        spi_result: Result<(), HalError>,
        /// RX bytes a transfer overwrites the buffer with; positions past the
        /// end are filled with 0xEE so stale-buffer reuse is detectable.
        spi_rx: Vec<u8>,
        /// TX contents of each transfer, captured before the RX overwrite.
        spi_tx_log: Vec<Vec<u8>>,
        driver_calls: Vec<bool>,
    }

    impl Default for MockHal {
        fn default() -> Self {
            Self {
                freq_result: Ok(0),
                freq_requests: Vec::new(),
                spi_result: Ok(()),
                spi_rx: Vec::new(),
                spi_tx_log: Vec::new(),
                driver_calls: Vec::new(),
            }
        }
    }

    impl ProgrammerHal for MockHal {
        async fn spi_transfer_in_place(&mut self, buf: &mut [u8]) -> Result<(), HalError> {
            self.spi_tx_log.push(buf.to_vec());
            self.spi_result?;
            for (i, byte) in buf.iter_mut().enumerate() {
                *byte = self.spi_rx.get(i).copied().unwrap_or(0xEE);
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
        let mut prog = SerProg::new(MockIo::new(input), hal);
        let err = block_on(prog.run()).unwrap_err();
        assert!(matches!(err, Error::UnexpectedEof));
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
        // CMDs 0x00-0x05, 0x08, 0x10-0x15
        assert_eq!(out[1], 0x3F);
        assert_eq!(out[2], 0x01);
        assert_eq!(out[3], 0x3F);
        assert!(out[4..].iter().all(|&b| b == 0));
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
        assert_eq!(
            out,
            [S_ACK, lo, hi, S_ACK, lo, hi, 0x00, S_ACK, lo, hi, 0x00]
        );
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
}
