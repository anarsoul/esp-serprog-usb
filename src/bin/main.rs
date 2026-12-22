#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use embedded_io_async::{ErrorType, Read, Write};
use esp_backtrace as _;
use esp_hal::{
    clock::CpuClock,
    delay::Delay,
    gpio::{Level, Output, OutputConfig},
    spi::{
        Mode,
        master::{self, SpiDma},
    },
    system::software_reset,
    time::{Instant, Rate},
    timer::timg::TimerGroup,
    usb::usb_serial_jtag::{self, UsbSerialJtag},
};
use serprog_protocol::{BUF_SIZE, HalError, ProgrammerHal, SerProg, spi_clock::SpiClock};

esp_bootloader_esp_idf::esp_app_desc!();

const DEFAULT_SPI_CLOCK_HZ: u32 = 1_000_000;
/// APB clock feeding the SPI clock divider.
const APB_CLOCK_HZ: u32 = 80_000_000;
/// Conservative cap: SPI2 is routed through the GPIO matrix and external bus
/// buffers, which aren't reliable at higher clocks. Requests above this are
/// clamped rather than rejected.
const MAX_SPI_CLOCK_HZ: u32 = 40_000_000;

/// The longest transfer esp-hal does in one piece (`MAX_DMA_SIZE` in its
/// `spi::master::dma`). It splits longer ones, and CS toggles in between.
const MAX_SPI_DMA_TRANSFER: usize = 32736;
// The write and read phases of an SPI operation are a single transfer.
const _: () = assert!(BUF_SIZE * 2 <= MAX_SPI_DMA_TRANSFER);

/// How long to poll the USB FIFOs before waiting for an interrupt.
///
/// A full-speed bus needs about 50 us per 64-byte packet, so within a transfer
/// the next packet normally makes it in time.
const USB_SPIN_TIME: esp_hal::time::Duration = esp_hal::time::Duration::from_micros(150);

/// USB Serial/JTAG that polls for a short time before it waits for an
/// interrupt.
///
/// The FIFOs hold a single packet, so the time from the end of one packet to
/// handling the next one directly limits the throughput. Polling saves an
/// interrupt, a task wake-up and arming a timeout per packet.
///
/// Cancel safe, like the driver: polling neither awaits nor consumes data.
struct SpinUsb<'d>(UsbSerialJtag<'d, esp_hal::Async>);

/// Poll `ready` until it returns `true` or [`USB_SPIN_TIME`] is over.
fn spin_until(mut ready: impl FnMut() -> bool) {
    let start = Instant::now();
    while !ready() && start.elapsed() < USB_SPIN_TIME {}
}

impl ErrorType for SpinUsb<'_> {
    type Error = usb_serial_jtag::IoError;
}

impl Read for SpinUsb<'_> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        spin_until(|| self.0.read_ready());
        Read::read(&mut self.0, buf).await
    }
}

impl Write for SpinUsb<'_> {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        spin_until(|| self.0.write_ready());
        Write::write(&mut self.0, buf).await
    }

    async fn flush(&mut self) -> Result<(), Self::Error> {
        spin_until(|| self.0.try_flush());
        Write::flush(&mut self.0).await
    }
}

struct EspHal<'a> {
    // No DMA copy buffers: they are only needed for data outside of internal
    // RAM, and transfers here are done in place, in a buffer on the stack or in
    // a static task.
    spi: SpiDma<'a, esp_hal::Async>,
    buffer_en: Output<'a>,
    power_en: Output<'a>,
}

impl ProgrammerHal for EspHal<'_> {
    async fn spi_transfer_in_place(&mut self, buf: &mut [u8]) -> Result<(), HalError> {
        self.spi
            .transfer_in_place_async(buf)
            .await
            .map_err(|_| HalError)
    }

    fn set_spi_frequency(&mut self, hz: u32) -> Result<u32, HalError> {
        let clock = SpiClock::for_request(APB_CLOCK_HZ, MAX_SPI_CLOCK_HZ, hz);

        let config = master::Config::default()
            .with_frequency(Rate::from_hz(clock.hal_request_hz()))
            .with_mode(Mode::_0);
        self.spi.apply_config(&config).map_err(|_| HalError)?;

        Ok(clock.actual_hz())
    }

    async fn set_output_drivers(&mut self, enable: bool) {
        // Both signals are active low.
        if enable {
            self.power_en.set_low();
            self.buffer_en.set_low();
        } else {
            self.buffer_en.set_high();
            self.power_en.set_high();
        }
        // Let the target power rail settle.
        self.delay_ms(500).await;
    }

    async fn delay_ms(&mut self, ms: u32) {
        Timer::after(Duration::from_millis(ms.into())).await;
    }
}

/// Called by esp-backtrace after it has logged a panic.
///
/// The reset turns `power_en` and `buffer_en` back into inputs, and their
/// pull-ups cut the power of the target.
#[unsafe(no_mangle)]
fn custom_halt() -> ! {
    // Let UART0 send the rest of the log: 128 bytes at 115200 baud.
    Delay::new().delay_millis(20);
    software_reset()
}

#[esp_rtos::main]
async fn main(_spawner: Spawner) -> ! {
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);
    // UART0 (TX = GPIO21): USB Serial/JTAG carries the serprog stream.
    esp_log::init_uart!(peripherals);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    let spi = master::Spi::new(
        peripherals.SPI2,
        master::Config::default()
            .with_frequency(Rate::from_hz(DEFAULT_SPI_CLOCK_HZ))
            .with_mode(Mode::_0),
    )
    .unwrap()
    .with_sck(peripherals.GPIO7)
    .with_miso(peripherals.GPIO6)
    .with_mosi(peripherals.GPIO5)
    .with_cs(peripherals.GPIO10)
    .with_dma(peripherals.DMA_CH0)
    .into_async();

    let usb_serial = UsbSerialJtag::new(
        peripherals.USB_DEVICE,
        peripherals.GPIO19,
        peripherals.GPIO18,
        usb_serial_jtag::Config::default(),
    )
    .unwrap()
    .into_async();

    let config = OutputConfig::default();

    // Active low, start disabled.
    let power_en = Output::new(peripherals.GPIO0, Level::High, config);
    let buffer_en = Output::new(peripherals.GPIO1, Level::High, config);

    let hal = EspHal {
        spi,
        buffer_en,
        power_en,
    };
    let mut prog = SerProg::new(SpinUsb(usb_serial), hal);

    loop {
        // run() only returns on a USB transport error, with the target powered
        // off. The async USB driver of esp-hal 1.3 never reports any.
        let err = prog.run().await.unwrap_err();
        log::error!("USB I/O error: {:?}; restarting serprog session", err);
    }
}
