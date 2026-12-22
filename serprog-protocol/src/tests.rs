#![allow(
    clippy::cast_possible_truncation,
    reason = "test patterns wrap around on purpose"
)]
#![allow(
    clippy::unused_async_trait_impl,
    reason = "the mocks implement async traits without waiting for anything"
)]

extern crate std;

use core::task::{Context, Waker};

use embedded_io_async::{ErrorKind, ErrorType};
use std::vec;
use std::vec::Vec;

use std::assert_matches;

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
    .await;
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
    assert_matches!(err, Error::UnexpectedEof);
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
    assert_eq!(out[..3], [S_ACK, 0x00, 0x10]); // 4096
    assert_eq!(out[3..7], [S_ACK, 0xFB, 0x0F, 0x00]); // 4091
    assert_eq!(out[7..], [S_ACK, 0x00, 0x10, 0x00]); // 4096
}

#[test]
fn spiop_accepts_reported_max_write_plus_opcode_and_address() {
    let len = REPORTED_MAX_WRITE_LEN + 5;
    let mut input = vec![S_CMD_O_SPIOP];
    input.extend_from_slice(&le24(len));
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
    assert_eq!(hal.spi_tx_log, Vec::<Vec<u8>>::new());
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
    assert_eq!(hal.spi_tx_log, Vec::<Vec<u8>>::new());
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
    assert_eq!(hal.spi_tx_log, Vec::<Vec<u8>>::new());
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
    input.extend_from_slice(&le24(read_len));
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
    assert_eq!(hal.freq_requests, []);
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
        assert_eq!(hal.spi_tx_log, Vec::<Vec<u8>>::new());
        assert_eq!(hal.freq_requests, []);
        assert_eq!(hal.driver_calls, []);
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
    assert_eq!(hal.delays, []);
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
    assert_eq!(hal.delays, []);
}

#[test]
fn io_error_ends_the_session() {
    let mut io = MockIo::new(&[S_CMD_S_PINSTATE, 1, S_CMD_O_SPIOP, 4, 0]);
    io.fail_at_end = true;
    let mut prog = SerProg::new(io, MockHal::default(), MockTimer::default());
    let err = block_on(prog.run(SessionParams::USB)).unwrap_err();
    assert_matches!(err, Error::Io(MockIoError));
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
        assert_eq!(prog.timer.delays, []);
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
    assert_eq!(prog.hal.spi_tx_log, Vec::<Vec<u8>>::new());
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
    assert_eq!(hal.spi_tx_log, Vec::<Vec<u8>>::new());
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
    assert_eq!(hal.spi_tx_log, Vec::<Vec<u8>>::new());
}
