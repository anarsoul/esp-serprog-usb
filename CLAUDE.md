# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Firmware for an ESP32-C3 that implements the `serprog` protocol (as used by
[flashrom](https://flashrom.org/)) over USB Serial/JTAG, bridging it to a
hardware SPI bus. It lets a host machine flash/read SPI NOR chips through the
ESP32-C3 acting as a USB-to-SPI programmer. The `schematics/`, `enclosure/`,
and KiCad project files describe the companion PCB/enclosure hardware; the
Rust firmware is what you'll typically be asked to modify.

## Build / lint / run

This is a `no_std` embedded binary target (`riscv32imc-unknown-none-elf`), built
with the **nightly** toolchain (pinned in `rust-toolchain.toml`, includes
`rust-src`). Target and `build-std` are already configured in
`.cargo/config.toml`, so plain `cargo` invocations from the repo root work:

```sh
cargo build --release      # matches CI
cargo fmt --all -- --check
cargo clippy --all-features --workspace -- -D warnings
```

There is no test suite (embedded, hardware-dependent binary).

Flashing/running on real hardware is done via `espflash` (configured as the
cargo runner for the target in `.cargo/config.toml`):

```sh
cargo run --release   # builds and flashes+monitors via `espflash flash --monitor --chip esp32c3`
```

CI (`.github/workflows/rust_ci.yml`) runs `cargo build --release`, `cargo fmt --check`,
and `cargo clippy -D warnings` on nightly — keep changes clean against all three.

## Architecture

Single binary crate: `src/bin/main.rs` (the `src/lib.rs` is just an empty
`#![no_std]` stub). Built on `esp-hal` + `esp-rtos` (embassy executor) async
runtime.

- **`EspSerProg`** struct owns the async SPI DMA bus (`SpiDmaBus`), the async
  USB Serial/JTAG interface (`UsbSerialJtag`), and two GPIO `Output` pins
  (`buffer_en`, `power_en`) that gate power/bus buffers to the target flash
  chip.
- **`run()`** is the main loop: read one command byte from USB, match on the
  `serprog` protocol command (`S_CMD_*` constants), read any additional
  argument bytes, act, and write a response back over USB. This function is
  marked `#[ram]` so it (and the code it inlines) executes from IRAM rather
  than flash — relevant if adding large new match arms or helper functions
  called from the hot loop.
- Supported `serprog` commands are deliberately a subset (see the bitmask
  returned by `S_CMD_Q_CMDS`): NOP, iface/cmds/pgmname/serbuf/bustype queries,
  read/write max-length queries, sync-nop, set bustype, SPI op
  (`S_CMD_O_SPIOP`), set SPI frequency, and set pin state (power/buffer
  enable). Adding a new serprog command means adding both the `S_CMD_*`
  handling arm *and* updating the `S_CMD_Q_CMDS` capability bitmask.
  `S_CMD_O_SPIOP` reuses a single `spi_buf` for both the write and read
  phases of a full-duplex SPI transfer (`transfer_in_place_async`), with the
  read/write lengths bounded by `BUF_SIZE` (4096).
- `main()` (the `#[esp_rtos::main]` entry point) does hardware bring-up:
  clock config, heap allocators (a small IRAM-reclaimed heap plus a larger
  general heap), timer group + `esp-rtos` scheduler start, SPI2 peripheral
  wiring (SCK=GPIO7, MISO=GPIO6, MOSI=GPIO5, CS=GPIO10) with DMA, USB Serial/JTAG
  init, and the `power_en`/`buffer_en` GPIOs (GPIO0/GPIO1) — then hands off to
  `EspSerProg::run()`, which never returns.
- `build.rs` is boilerplate from the `esp-hal` project template (adds the
  `linkall.x` linker script and prints friendlier link-error hints); it isn't
  specific to this project's logic.
