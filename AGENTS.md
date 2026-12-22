# AGENTS.md

This file provides guidance to AI coding agents when working with code in this
repository. `CLAUDE.md` is a symlink to it.

## What this is

Firmware for an ESP32-C3 that implements the `serprog` protocol (as used by
[flashrom](https://flashrom.org/)) over USB Serial/JTAG, bridging it to a
hardware SPI bus, and optionally over TCP on WiFi. It lets a host machine flash/read SPI NOR chips through the
ESP32-C3 acting as a USB-to-SPI programmer. `schematics/` (KiCad project in
`schematics/kicad/`) and `enclosure/` describe the companion PCB/enclosure
hardware; the Rust firmware is what you'll typically be asked to modify.

## Language

All documentation, code comments, commit messages and other text in this
repository are written in English only, regardless of the language used in
the conversation.

## Build / lint / test / run

Cargo workspace with two crates:

- **root crate `esp-serprog-usb`** — the `no_std` firmware binary
  `esp-serprog` (`riscv32imc-unknown-none-elf`, stable toolchain
  version pinned in `rust-toolchain.toml`). The target is preconfigured in `.cargo/config.toml`,
  so plain `cargo` invocations from the repo root build for the device.
- **`serprog-protocol/`** — `no_std` library with the transport/hardware-agnostic
  serprog protocol logic. Its unit tests run on the host.

```sh
cargo build --release      # firmware, matches CI
cargo fmt --all -- --check
cargo clippy --all-features --workspace -- -D warnings
cargo clippy -p serprog-protocol --tests --target x86_64-unknown-linux-gnu -- -D warnings
cargo test -p serprog-protocol --target x86_64-unknown-linux-gnu   # host tests
```

Flashing/running on real hardware is done via `espflash` (configured as the
cargo runner for the target in `.cargo/config.toml`):

```sh
cargo run --release   # builds and flashes+monitors via `espflash flash --monitor --chip esp32c3`
```

Logs and panic backtraces go to UART0 (TX = GPIO21, 115200 baud) through
`esp-log`, filtered by `ESP_LOG` from `.cargo/config.toml`. USB Serial/JTAG
carries only the serprog stream, so the espflash monitor shows no firmware logs
over USB.

CI (`.github/workflows/rust_ci.yml`) runs all the commands above on the
toolchain from `rust-toolchain.toml` — keep changes clean against all of them.
It also keeps the merged flash image as a workflow artifact and fails if a
dependency has a license that `about.toml` doesn't accept.

## Releases

Pushing a `v*` tag that matches the version in the root `Cargo.toml` runs
`.github/workflows/release.yml`: CI, a GitHub release, then the web installer
(`docs/index.html`, ESP Web Tools), which is deployed to the `gh-pages` branch
next to the images of all releases. `scripts/stage-page.sh` puts the page
together and tells how to try it locally. Tags with a hyphen (`v1.0.0-rc1`) make
pre-releases and leave the installer alone.

## Architecture

Built on `esp-hal` + `esp-rtos` (embassy executor) async runtime.

- **`serprog-protocol`** owns the protocol: `S_CMD_*`/ACK/NAK constants,
  `BUF_SIZE` (4096, max SPI op length; `Q_WRNMAXLEN` reports 5 less), and `SerProg<IO, HAL>::run()` — the
  command loop (read command byte, act, respond). It is generic over the
  transport (`embedded_io_async::Read + Write`), a `ProgrammerHal` trait (chip
  select, SPI in-place transfer, set-SPI-frequency returning the *actual* Hz
  set, driver/power enable including settle delay) and a `Timer` trait for the
  timeouts (separate, since a timeout can run during an SPI transfer).
  Protocol-level failures (unknown command, zero frequency, unsupported bus,
  SPI op with a zero-length write, an oversize write/read or a failed transfer) are
  reported to the host as NAK — rejected SPI ops drain their payload first to
  keep the stream in sync; `run()` only returns on a transport error (EOF
  included), and the caller restarts the session. If the host goes silent for
  `COMMAND_TIMEOUT_MS` inside a command, the command is dropped without a
  response; read arguments with `read_args()` to get this. If the drivers are
  enabled and the host neither sends commands nor reads responses for
  `IDLE_TIMEOUT_MS`, the target is powered off and SPI ops are NAKed until the
  next `S_CMD_S_PINSTATE`; a transport error powers it off too. `S_CMD_O_SPIOP`
  reuses one `spi_buf` for both phases of a full-duplex `transfer_in_place` and
  overwrites the last TX byte with ACK so ACK + read data go out as
  contiguous writes. Reads longer than `read_chunk` are split into several
  transfers under one chip select: a chunk goes to the host while the next one
  is read. An SPI error after the first chunk can't be NAKed anymore, so it
  ends the response early. Adding a new serprog command means adding both the
  `S_CMD_*` arm *and* updating the `S_CMD_Q_CMDS` capability bitmask (its unit
  test too). Tests at the bottom of `lib.rs` drive `run()` with scripted mock
  IO/HAL — add cases for any protocol change.
  `run()` takes `SessionParams`: the sizes that suit the transport, and
  `quiet_timeout_ms`, after which it returns `Ok` if the host is silent between
  commands and the target is off.
  `S_CMD_O_SPIPOLL` (0x19) is our extension of the protocol, not agreed with
  flashrom yet: it repeats an SPI operation until a status byte matches, so that
  a patched flashrom can send many pages without waiting for responses. It gives
  up after `IDLE_TIMEOUT_MS`.
- **`src/bin/esp-serprog/net.rs`** is WiFi (`esp-radio`, station only) and the
  TCP socket (`embassy-net`, port 5000). The network comes from
  `SERPROG_WIFI_SSID`/`SERPROG_WIFI_PASSWORD` at build time; without an SSID
  the radio stays off and there is no heap. DHCP starts 500 ms after the
  station connects, because the first frames are lost otherwise, and the
  transmit power is limited for the antenna of the SuperMini.
- **`Transport`** in `main.rs` gives the programmer to one host at a time: the
  first one to send a byte on USB or to connect over TCP. USB is released after
  2 s of silence with the target off, TCP when the connection ends. Its
  `flush()` does nothing for TCP: embassy-net would wait for the host's ACK.
- **`src/bin/esp-serprog/main.rs`** is board bring-up plus `EspHal` (the `ProgrammerHal`
  impl): clock config, timer group + `esp-rtos` scheduler start, SPI2 wiring
  (SCK=GPIO7, MISO=GPIO6, MOSI=GPIO5) with DMA (in place, without copy
  buffers; the CPU does transfers of up to 64 bytes), CS=GPIO10 as a plain
  GPIO, USB Serial/JTAG init (wrapped in `SpinUsb`, which polls the
  single-packet FIFOs briefly before waiting for an interrupt; this is what the
  throughput depends on), and the active-low `power_en`/`buffer_en` GPIOs
  (GPIO0/GPIO1). A panic is logged and then resets the chip (`custom_halt`), which cuts target power
  through the pull-ups on these pins.
  `EspHal::set_spi_frequency` computes the clock with `SpiClock` from
  `serprog-protocol/src/spi_clock.rs`: the highest frequency not exceeding the
  request, clamped to 78 125 Hz – 40 MHz, independent of esp-hal's own divider
  search. The SPI driver itself is placed in RAM via
  `ESP_HAL_CONFIG_PLACE_SPI_MASTER_DRIVER_IN_RAM` in `.cargo/config.toml`.
- **`ld/rwtext_hook.x`** lists the rest of the code that runs from RAM: the
  firmware itself, the executor, and the network stack. The WiFi throughput
  depends on it. It matches parts of mangled symbol names, and a pattern that
  matches nothing is not an error, so check the result with
  `nm -SC --size-sort` after changing it or updating the toolchain or the
  dependencies: code in RAM is at `0x4038…`–`0x403c…`, in flash at `0x42…`.
- `build.rs` is boilerplate from the `esp-hal` project template (adds the
  `linkall.x` linker script and the `ld/` directory, and prints friendlier link-error hints); it isn't
  specific to this project's logic.
