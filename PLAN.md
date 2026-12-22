# Improvement plan

Based on the project review from 2026-12-21. Items are listed in the order
they should be done. Each item is a separate commit (or a short series), and
all four CI commands from `CLAUDE.md` must pass after each one.

"Verify" means the statement comes from reading the code or from neighbouring
crate versions and has to be confirmed before changing anything.

## 0. Before starting

- [ ] Commit the refactoring that currently sits in the index (the
      `serprog-protocol` split) so the migration starts from a clean tree.
- [ ] Add `schematics/kicad/esp-serprog-backups/` to `.gitignore`.

## 1. Migrate to a fresh toolchain and fresh dependencies

Done first: items 2–3 depend on the behaviour of the new esp-hal version.

### Toolchain

- [ ] Pin a specific date in `rust-toolchain.toml` (`nightly-YYYY-MM-DD`)
      instead of the floating `nightly`. The local toolchain is currently
      `1.102.0-nightly (2026-11-12)`; pick a recent nightly the build passes
      on.
- [ ] CI: drop `toolchain: nightly` from the workflow and take the toolchain
      from `rust-toolchain.toml`, so the version is defined in one place.
- [ ] Raise `rust-version` in both `Cargo.toml` files to what the new
      dependencies actually require.
- [ ] Evaluate moving to stable: nightly seems to be needed only for
      `-Z stack-protector=all` (verify). If so, decide which matters more.
- [ ] Fix `CLAUDE.md`: it calls the toolchain "pinned"; make it match the
      outcome.

### Dependencies

| Crate                    | Current | Latest                          |
| ------------------------ | ------- | ------------------------------- |
| `esp-hal`                | 1.0.0   | 1.3.0                           |
| `esp-rtos`               | 0.2.0   | 0.5.0                           |
| `esp-bootloader-esp-idf` | 0.4.0   | 0.7.0                           |
| `esp-alloc`              | 0.9.0   | 0.12.0                          |
| `esp-backtrace`          | 0.18.1  | 0.21.0                          |
| `esp-println`            | 0.16.1  | 0.19.0 (deprecated → `esp-log`) |
| `embassy-executor`       | 0.9.1   | 0.10.0                          |
| `embassy-time`           | 0.5.0   | 0.5.2                           |
| `embedded-io-async`      | 0.7.0   | 0.7.0                           |

- [ ] Update versions and features in `Cargo.toml`, go through the
      changelog/migration guide of every esp crate, and fix the build
      (`main.rs`: initialization, `esp_rtos::start`, SPI/DMA,
      `UsbSerialJtag`, allocator macros).
- [ ] `esp-println` is deprecated in favour of `esp-log`: migrate right away,
      together with item 3 (where diagnostics go).
- [ ] Remove `static_cell` and `critical-section` from the dependencies if
      they are still unused after the migration (they are unused now).
- [ ] `Cargo.lock` has two versions of `embedded-io-async` (0.6.1 and
      0.7.0) — check whether the duplicate goes away after the update.
- [ ] Check that `ESP_HAL_CONFIG_PLACE_SPI_MASTER_DRIVER_IN_RAM` in
      `.cargo/config.toml` still exists under that name.
- [ ] Test on hardware: read the chip ID, read/write/verify a chip at
      several `spispeed` values.

## 2. SPI frequency (`S_SPIFREQ`)

Problem: `actual_spi_frequency` in `src/bin/main.rs` mirrors the internal
algorithm of esp-hal 1.0.0 ("nearest divider"). It can set a frequency
*above* the requested one (35 MHz → 40 MHz), and esp-hal 1.3.0 already uses a
different algorithm (`divider_pair`: the highest frequency not exceeding the
target), so after item 1 the mirror would start lying to the host.

- [ ] Compute the divider ourselves: `div = ceil(APB / hz)`, honour the
      `n ∈ 2..=64`, `pre ∈ 1..=16` limits, derive the exact achievable
      frequency `≤ hz`, and pass exactly that to esp-hal. The result then no
      longer depends on esp-hal's algorithm.
- [ ] Move this math somewhere host-testable (a module in `serprog-protocol`
      or a small separate crate) and cover it with tests: the 78 125 Hz and
      40 MHz bounds, awkward values (35 MHz, 30 MHz, 1 MHz), and the
      `actual <= requested` invariant.
- [ ] Check the serprog spec wording for requests below the minimum (NAK or
      lowest supported frequency) and follow it.

## 3. Keep diagnostics out of the serprog stream

Problem: `esp-println` is built with default features, including `auto` —
output goes to USB Serial/JTAG when it is connected, i.e. into the same
channel as the protocol. That covers the `println!` in `main.rs` and the
panic backtrace.

- [ ] Route logs and backtraces to UART0 (disable default features, keep
      `uart`; the equivalent setting when migrating to `esp-log`), or drop
      the output entirely.
- [ ] Verify on hardware that a panic writes nothing to the USB stream.

## 4. Timeout inside a command

Problem: if the host dies mid-command (the `O_SPIOP` header arrived, the
payload did not), `read_exact` waits forever, and the next flashrom run
cannot synchronize — its NOP/SYNCNOP bytes get consumed as payload (up to
4096 bytes).

- [ ] Add a timer abstraction to `serprog-protocol` (a `ProgrammerHal`
      method or a separate trait) and a timeout between argument/payload
      bytes (~1 s). On timeout, go back to waiting for a command without
      sending a response.
- [ ] Waiting for the *first* byte of a command stays unbounded (except for
      item 5).
- [ ] Tests: a `MockIo` mode that stalls mid-command; after the timeout the
      next command is parsed correctly.

## 5. Target power on failures

- [ ] Panic: reset instead of halting forever with `power_en`/`buffer_en`
      still asserted (`custom-halt` in `esp-backtrace`, or a watchdog).
- [ ] Session restart in `main.rs`: disable the drivers before the next
      `run()`.
- [ ] Check the read error type of `UsbSerialJtag`: if it is `Infallible`,
      `run()` never returns on hardware and the restart branch is dead —
      then simplify the code or make the branch meaningful.
- [ ] Idle timeout: no commands for N seconds while the drivers are enabled —
      cut power. Decide whether it is wanted (it may get in the way of a
      "power on and probe" workflow).

## 6. `Q_WRNMAXLEN`

Problem (verify against flashrom sources): flashrom treats the value as the
maximum *data* length and adds the opcode and address on top (up to 5 bytes).
It does not bite in practice — writes are split by the 256-byte page.

- [ ] Report `BUF_SIZE - 5`, or accept `write_len` up to `BUF_SIZE + 5`;
      update the `query_serbuf_and_max_lengths` test.

## 7. Cleanup and regression guards

- [ ] `const` assertion: the DMA buffer (`dma_buffers!(BUF_SIZE * 2)`) holds
      a maximum-size operation in one piece; otherwise `SpiDmaBus` splits the
      transfer and the hardware CS toggles in the middle.
- [ ] The 100 KB of heap (`heap_allocator!` ×2) is a template leftover. Check
      whether `esp-rtos` needs an allocator at all with a single embassy
      task; keep the minimum.
- [ ] Tests: transport error (`Error::Io`); `MockIo` with short reads
      (1–64 bytes, like the real USB FIFO).

## 8. Documentation and CI

- [ ] `README.md`: what this is, pinout, build and flashing, an example
      `flashrom -p serprog:dev=/dev/ttyACM0,spispeed=…`, limitations
      (78 kHz – 40 MHz, SPI only).
- [ ] `license = "MIT"` in both `Cargo.toml` files.
- [ ] CI: a separate clippy run with `--tests` on the host target for
      `serprog-protocol`.
- [ ] CI: publish the firmware binary as an artifact / tagged release.
- [ ] Update `CLAUDE.md` once everything is done (architecture, frequencies,
      timeouts).
