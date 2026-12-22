# esp-serprog-usb

Firmware that turns an ESP32-C3 into a USB programmer for SPI NOR flash chips.
It speaks the `serprog` protocol of [flashrom](https://flashrom.org/) over the
chip's built-in USB Serial/JTAG, so it needs no drivers and no USB-UART bridge.

<img src="docs/programmer.jpg" width="640" alt="The assembled programmer in its 3D-printed enclosure, with a ribbon cable plugged into the target header">

The repository also has a companion board for the ESP32-C3 SuperMini module
([schematic](schematics/esp-serprog.pdf),
[interactive BOM](schematics/ibom.html), [gerbers](schematics/esp-serprog.zip),
[KiCad project](schematics/kicad)) with switched target power and level
shifters, and an [enclosure](enclosure) for it. The board can be ordered from its
[PCBWay project page](https://www.pcbway.com/project/shareproject/ESP32_C3_USB_SPI_Flash_Programmer_flashrom_serprog_232f2578.html).

<img src="docs/board-front.jpg" height="400" alt="Front of the board: the ESP32-C3 SuperMini module, the DediProg header J1 and the voltage jumper JP1"> <img src="docs/board-back.jpg" height="400" alt="Back of the board: the 1.8 V regulator, the level shifter and the power switch">

## Install

From the browser, with Chrome or Edge on a desktop computer:
**<https://anarsoul.github.io/esp-serprog-usb/>**

Or with [espflash](https://github.com/esp-rs/espflash) and
`esp-serprog-v<version>.bin` from the
[releases](https://github.com/anarsoul/esp-serprog-usb/releases):

```sh
espflash write-bin --chip esp32c3 0x0 esp-serprog-v<version>.bin
```

If the port doesn't show up, hold the **BOOT** button while plugging the module
in. On Linux your user needs access to `/dev/ttyACM0`, usually through the
`dialout` or `uucp` group.

## Use

> **Check the voltage first.** Jumper JP1 of the board selects 3.3 V or 1.8 V
> for the target. 3.3 V can destroy a 1.8 V chip, and flashrom can't tell you
> about a wrong setting: the chip may well answer.

```sh
P=serprog:dev=/dev/ttyACM0,spispeed=20M

flashrom -p $P                  # detect the chip
flashrom -p $P -r backup.bin    # read
flashrom -p $P -w image.bin     # erase, write and verify
```

- `spispeed` selects the SPI clock, 1 MHz by default. The firmware uses the
  highest clock that doesn't exceed the request: 80 MHz divided by an integer,
  from 78.125 kHz to 40 MHz. 35M, for example, gives 26.67 MHz.
- Reading is limited by USB to about 750 KB/s: a 16 MB chip takes less than
  half a minute.
- The target is powered only while flashrom runs. If flashrom dies, the power
  goes off after 10 s.
- If the chip isn't detected, or is detected as a different one each time, check
  the contact of the clip or socket, and try a lower `spispeed`.

Only SPI is supported, in mode 0 with a single data line.

### WiFi

The firmware can also serve flashrom over TCP. This is off in the released
images: the network is set when building the firmware.

```sh
SERPROG_WIFI_SSID=network SERPROG_WIFI_PASSWORD=password cargo run --release

flashrom -p serprog:ip=192.168.1.50:5000,spispeed=20M
```

- The programmer gets its address by DHCP, under the name `esp-serprog`, and
  writes it to the log on the UART.
- **Anyone on the network can use the programmer**: serprog has no
  authentication or encryption. The firmware image contains the WiFi password.
- USB keeps working. Only one host at a time is served; another one waits until
  the first is done.

### Windows

Install [MSYS2](https://www.msys2.org/), and in its UCRT64 shell run
`pacman -S mingw-w64-ucrt-x86_64-flashrom`. The commands are the same, with the
COM port from the Device Manager: `P=serprog:dev=COM5,spispeed=20M`.

If you prefer a GUI, [FlashGUI](https://github.com/iCE-HACK3R/FlashGUI) is a
third-party frontend for flashrom. Type the same `serprog:...` string into its
programmer field. We haven't tested it with this programmer.

## Pinout

| Signal                         | ESP32-C3 | Board header J1 |
| ------------------------------ | -------- | --------------- |
| Target power                   | —        | 5               |
| GND                            | GND      | 6               |
| CS                             | GPIO10   | 7               |
| SCK                            | GPIO7    | 8               |
| MISO                           | GPIO6    | 9               |
| MOSI                           | GPIO5    | 10              |
| IO3 / HOLD / RESET (pulled up) | —        | 12              |
| Power enable, active low       | GPIO0    | —               |
| Buffer enable, active low      | GPIO1    | —               |
| Log output (UART, 115200 baud) | GPIO21   | —               |

J1 follows the DediProg 2x7 header; its other pins are not connected.

The firmware also works without the board, with a 3.3 V chip wired straight to
the module. Pull HOLD and WP of the chip up to 3.3 V. Its power is not switched
then.

## Build

Install Rust with [rustup](https://rustup.rs/), which picks the toolchain from
`rust-toolchain.toml`, and `espflash`:

```sh
cargo run --release             # build and flash a module on USB
cargo test -p serprog-protocol --target x86_64-unknown-linux-gnu
```

Firmware logs go to the UART and not to USB, which carries only the protocol.
[`AGENTS.md`](AGENTS.md) describes the code.

`scripts/bench.py` measures the latency and the read throughput, over USB
(`/dev/ttyACM0`) or TCP (`192.168.1.50:5000`). It needs no target.

A release is made by pushing a `v*` tag that matches the version in
`Cargo.toml`: CI attaches the firmware to a GitHub release and updates the web
installer.

## License

[MIT](LICENSE-MIT)
