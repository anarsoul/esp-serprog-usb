# Improvement plan

Based on the project review from 2026-12-21. Items are listed in the order
they should be done. Each item is a separate commit (or a short series), and
all four CI commands from `CLAUDE.md` must pass after each one.

"Verify" means the statement comes from reading the code or from neighbouring
crate versions and has to be confirmed before changing anything.

## 0. Before starting

- [x] Commit the refactoring that currently sits in the index (the
      `serprog-protocol` split) so the migration starts from a clean tree.
- [x] Add `schematics/kicad/esp-serprog-backups/` to `.gitignore`.

## 1. Migrate to a fresh toolchain and fresh dependencies

Done first: items 2–3 depend on the behaviour of the new esp-hal version.

### Toolchain

- [x] Pin the toolchain in `rust-toolchain.toml` instead of the floating
      `nightly`: stable `1.100`.
- [x] CI: drop `toolchain: nightly` from the workflow and take the toolchain
      from `rust-toolchain.toml`, so the version is defined in one place.
- [x] Raise `rust-version` in both `Cargo.toml` files to what the new
      dependencies actually require.
- [x] Move to stable: nightly was needed only for `-Z stack-protector=all`,
      which was dropped.
- [x] Fix `CLAUDE.md`: it calls the toolchain "pinned"; make it match the
      outcome.

### Dependencies

| Crate                    | Before  | After                           |
| ------------------------ | ------- | ------------------------------- |
| `esp-hal`                | 1.0.0   | 1.3.0                           |
| `esp-rtos`               | 0.2.0   | 0.5.0                           |
| `esp-bootloader-esp-idf` | 0.4.0   | 0.7.0                           |
| `esp-alloc`              | 0.9.0   | 0.12.0                          |
| `esp-backtrace`          | 0.18.1  | 0.21.0                          |
| `esp-println`            | 0.16.1  | replaced by `esp-log` 0.1.0     |
| `embassy-executor`       | 0.9.1   | 0.10.0                          |
| `embassy-time`           | 0.5.0   | 0.5.2                           |
| `embedded-io-async`      | 0.7.0   | 0.7.0                           |

- [x] Update versions and features in `Cargo.toml`, go through the
      changelog/migration guide of every esp crate, and fix the build
      (`main.rs`: initialization, `esp_rtos::start`, SPI/DMA,
      `UsbSerialJtag`, allocator macros).
- [x] `esp-println` is deprecated in favour of `esp-log`: migrate right away,
      together with item 3 (where diagnostics go).
- [x] Remove `static_cell` and `critical-section` from the dependencies if
      they are still unused after the migration (they are unused now).
- [x] `Cargo.lock` has two versions of `embedded-io-async` (0.6.1 and
      0.7.0): the duplicate stays, esp-hal 1.3.0 depends on both.
- [x] Check that `ESP_HAL_CONFIG_PLACE_SPI_MASTER_DRIVER_IN_RAM` in
      `.cargo/config.toml` still exists under that name.
- [x] Test on hardware: read the chip ID, read/write/verify a chip at
      several `spispeed` values.

## 2. SPI frequency (`S_SPIFREQ`)

Problem: `actual_spi_frequency` in `src/bin/main.rs` mirrors the internal
algorithm of esp-hal. Item 1 synced it with esp-hal 1.3.0 (`divider_pair`: the
highest frequency not exceeding the target), but the next change of that
algorithm would make it lie to the host again.

- [x] Compute the divider ourselves: `div = ceil(APB / hz)`, honour the
      `n ∈ 2..=64`, `pre ∈ 1..=16` limits, derive the exact achievable
      frequency `≤ hz`, and pass exactly that to esp-hal. The result then no
      longer depends on esp-hal's algorithm.
- [x] Move this math somewhere host-testable (a module in `serprog-protocol`
      or a small separate crate) and cover it with tests: the 78 125 Hz and
      40 MHz bounds, awkward values (35 MHz, 30 MHz, 1 MHz), and the
      `actual <= requested` invariant.
- [x] Follow the serprog spec for requests below the minimum: use the lowest
      supported frequency instead of a NAK.

## 3. Keep diagnostics out of the serprog stream

Problem: `esp-println` wrote to USB Serial/JTAG when it was connected, i.e.
into the same channel as the protocol.

- [x] Route logs and backtraces to UART0 (done in item 1 with `esp-log`).
- [x] Verify on hardware that a panic writes nothing to the USB stream. (The
      boot ROM and the bootloader still print there after a reset.)

## 4. Timeout inside a command

Problem: if the host dies mid-command (the `O_SPIOP` header arrived, the
payload did not), `read_exact` waits forever, and the next flashrom run
cannot synchronize — its NOP/SYNCNOP bytes get consumed as payload (up to
4096 bytes).

- [x] Add a timer abstraction to `serprog-protocol` (a `ProgrammerHal`
      method or a separate trait) and a timeout between argument/payload
      bytes (700 ms: it must expire within the 1 s pause of flashrom's
      synchronization). On timeout, go back to waiting for a command
      without sending a response.
- [x] Waiting for the *first* byte of a command stays unbounded (except for
      item 5).
- [x] Tests: a `MockIo` mode that stalls mid-command; after the timeout the
      next command is parsed correctly.

## 5. Target power on failures

- [x] Panic: reset instead of halting forever with `power_en`/`buffer_en`
      still asserted (`custom-halt` in `esp-backtrace`).
- [x] Session restart: `run()` disables the drivers before it returns.
- [x] `UsbSerialJtag` never reports errors in async mode, so `run()` never
      returns on hardware; the restart loop in `main.rs` is kept minimal.
- [x] Idle timeout: 10 s without commands or with an unread response while the
      drivers are enabled cuts the power. SPI ops are NAKed until the host sets
      the driver state again.

## 6. `Q_WRNMAXLEN`

flashrom treats the value as the maximum *data* length and adds the opcode and
address on top (up to 5 bytes), while the serprog spec defines it as the limit
for the whole write phase. It did not bite in practice — writes are split by the
256-byte page.

- [x] Report `BUF_SIZE - 5` and keep accepting writes up to `BUF_SIZE`, which
      satisfies both.

## 7. Cleanup and regression guards

- [x] `const` assertion: esp-hal does a maximum-size operation in one piece;
      otherwise it splits the transfer and the hardware CS toggles in the
      middle. The DMA copy buffers were unused with esp-hal 1.3 and are gone.
- [x] Remove the 100 KB of heap: `esp-rtos` needs an allocator only for threads
      and `esp-radio`.
- [x] Tests: transport error (`Error::Io`); `MockIo` with short reads and writes
      (1–64 bytes, like the real USB FIFO).

## 8. Documentation and CI

- [x] `README.md`: what this is, installation, usage, limitations, pinout,
      build.
- [x] `license = "MIT"` in both `Cargo.toml` files.
- [x] CI: a separate clippy run with `--tests` on the host target for
      `serprog-protocol`.
- [x] CI: the firmware image as an artifact, releases from `v*` tags, and a web
      installer.
- [x] Update `AGENTS.md` (architecture, frequencies, timeouts).
- [ ] After the first release: turn on GitHub Pages for the `gh-pages` branch
      and try the web installer.

## 9. Hardware files

- [x] Regenerate the gerbers (`schematics/esp-serprog.zip`) from the current
      KiCad project: they predated R5, the 10K pull-up of `HEADER_IO3` that the
      schematic, the layout and the BOM have. Not urgent: in practice targets
      work without the pull-up.
