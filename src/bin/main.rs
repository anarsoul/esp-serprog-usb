#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use esp_alloc as _;
use esp_backtrace as _;
use esp_hal::{
    clock::CpuClock,
    dma::{DmaRxBuf, DmaTxBuf},
    dma_buffers,
    gpio::{Level, Output, OutputConfig},
    interrupt::software::SoftwareInterruptControl,
    ram,
    spi::{
        Mode,
        master::{self, SpiDmaBus},
    },
    time::Rate,
    timer::timg::TimerGroup,
    usb_serial_jtag::UsbSerialJtag,
};
use esp_println::println;
use serprog_protocol::{BUF_SIZE, HalError, ProgrammerHal, SerProg};

esp_bootloader_esp_idf::esp_app_desc!();

const DEFAULT_SPI_CLOCK_HZ: u32 = 1_000_000;
/// APB clock feeding the SPI clock divider.
const APB_CLOCK_HZ: u32 = 80_000_000;
/// Lowest divider output (APB / (pre_max * n_max)); esp-hal rejects anything
/// below this as FrequencyOutOfRange.
const MIN_SPI_CLOCK_HZ: u32 = APB_CLOCK_HZ / (16 * 64);
/// Conservative cap: SPI2 is routed through the GPIO matrix and external bus
/// buffers, which aren't reliable at higher clocks. Requests above this are
/// clamped rather than rejected.
const MAX_SPI_CLOCK_HZ: u32 = 40_000_000;

/// The SPI clock the hardware will actually produce for `target_hz`.
///
/// Mirrors the divider search in esp-hal's `spi::master::Config::recalculate`
/// (clock = APB / (pre * n), n in 2..=64, pre in 1..=16, nearest match,
/// higher n preferred on ties), since esp-hal doesn't expose the result.
fn actual_spi_frequency(target_hz: u32) -> u32 {
    let target = target_hz as i32;
    let source = APB_CLOCK_HZ as i32;

    if target > (source / 4) * 3 {
        // esp-hal uses the APB clock directly in this range.
        return APB_CLOCK_HZ;
    }

    let mut best = source;
    let mut best_err = i32::MAX;
    for n in 2..=64 {
        let pre = (((source / n) + target / 2) / target).clamp(1, 16);
        let freq = source / (pre * n);
        let err = (freq - target).abs();
        if err <= best_err {
            best_err = err;
            best = freq;
        }
    }
    best as u32
}

struct EspHal<'a> {
    spi: SpiDmaBus<'a, esp_hal::Async>,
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
        if hz < MIN_SPI_CLOCK_HZ {
            // The serprog spec wants the closest frequency not exceeding the
            // request, which doesn't exist below the hardware minimum.
            return Err(HalError);
        }
        let hz = hz.min(MAX_SPI_CLOCK_HZ);

        let config = master::Config::default()
            .with_frequency(Rate::from_hz(hz))
            .with_mode(Mode::_0);
        self.spi.apply_config(&config).map_err(|_| HalError)?;

        Ok(actual_spi_frequency(hz))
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
        Timer::after(Duration::from_millis(500)).await;
    }
}

#[esp_rtos::main]
async fn main(_spawner: Spawner) -> ! {
    esp_println::logger::init_logger_from_env();
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    // for alloc
    esp_alloc::heap_allocator!(#[ram(reclaimed)] size: 64 * 1024);
    esp_alloc::heap_allocator!(size: 36 * 1024);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    let sw_int = SoftwareInterruptControl::new(peripherals.SW_INTERRUPT);
    esp_rtos::start(timg0.timer0, sw_int.software_interrupt0);

    let (dma_rx_buffer, rx_descriptors, dma_tx_buffer, tx_descriptors) = dma_buffers!(BUF_SIZE * 2);
    let dma_rx_buf = DmaRxBuf::new(rx_descriptors, dma_rx_buffer).unwrap();
    let dma_tx_buf = DmaTxBuf::new(tx_descriptors, dma_tx_buffer).unwrap();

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
    .with_buffers(dma_rx_buf, dma_tx_buf)
    .into_async();

    let usb_serial = UsbSerialJtag::new(peripherals.USB_DEVICE).into_async();

    let config = OutputConfig::default();

    // Active low, start disabled.
    let power_en = Output::new(peripherals.GPIO0, Level::High, config);
    let buffer_en = Output::new(peripherals.GPIO1, Level::High, config);

    let hal = EspHal {
        spi,
        buffer_en,
        power_en,
    };
    let mut prog = SerProg::new(usb_serial, hal);

    loop {
        // run() only returns on a USB transport error; start a new session.
        let err = prog.run().await.unwrap_err();
        println!("USB I/O error: {:?}; restarting serprog session", err);
    }
}
