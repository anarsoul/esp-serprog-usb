//! WiFi and the TCP side of the serprog transport.
//!
//! The network is configured at build time with the environment variables
//! `SERPROG_WIFI_SSID` and `SERPROG_WIFI_PASSWORD`. Without an SSID the radio
//! stays off.

use embassy_executor::Spawner;
use embassy_net::{
    ConfigV4, DhcpConfig, Runner, Stack, StackResources,
    tcp::{AcceptError, State, TcpSocket},
};
use embassy_time::{Duration, Timer, with_timeout};
use esp_hal::{peripherals::WIFI, ram, rng::Rng};
use esp_radio::wifi::{
    AuthenticationMethodConfig, Config, ControllerConfig, Interface, WifiController, WifiError,
    sta::StationConfig,
};
use static_cell::{ConstStaticCell, StaticCell};

const SSID: Option<&str> = option_env!("SERPROG_WIFI_SSID");
const PASSWORD: Option<&str> = option_env!("SERPROG_WIFI_PASSWORD");

const TCP_PORT: u16 = 5000;
const HOSTNAME: &str = "esp-serprog";

/// Payload of a full TCP segment: the MTU of esp-radio (1492) without the
/// Ethernet, IPv4 and TCP headers.
pub const MSS: usize = 1492 - 14 - 20 - 20;

/// Holds the longest command: an SPI operation with 4 KB to write.
const TCP_RX_BUF: usize = 8 * 1024;
/// Holds the longest response and more, so that writing never waits for an
/// acknowledgement.
const TCP_TX_BUF: usize = 8 * 1024;

/// A client that vanished is noticed after [`TCP_TIMEOUT`]: a live one answers
/// the keep-alives.
const TCP_KEEP_ALIVE: Duration = Duration::from_secs(3);
const TCP_TIMEOUT: Duration = Duration::from_secs(10);

/// The driver reports the station connected before it can pass a frame. A DHCP
/// discover sent right away is lost, and smoltcp repeats it only after 10 s.
const LINK_SETTLE: Duration = Duration::from_millis(500);

/// Transmit power limit in units of 0.25 dBm: 11 dBm. The antenna of the
/// ESP32-C3 SuperMini is mismatched, and more power makes the uplink worse:
/// reads take twice as long at 17 dBm, and at 20 dBm there is no connection.
const MAX_TX_POWER: i8 = 44;

const RECONNECT_DELAY: Duration = Duration::from_secs(5);

/// Join the configured network in the background and return the socket for
/// [`accept`]. `None` if there is no usable configuration.
pub fn start(spawner: Spawner, wifi: WIFI<'static>) -> Option<TcpSocket<'static>> {
    let Some(ssid) = SSID.filter(|ssid| !ssid.is_empty()) else {
        log::info!("WiFi is not configured");
        return None;
    };

    // Only the radio uses the heap. The first part is RAM that the bootloader
    // no longer needs.
    esp_alloc::heap_allocator!(#[ram(reclaimed)] size: 64 * 1024);
    esp_alloc::heap_allocator!(size: 48 * 1024);

    let controller = match controller(wifi, ssid, PASSWORD.unwrap_or("")) {
        Ok(controller) => controller,
        Err(e) => {
            log::error!("WiFi initialization failed: {e:?}");
            return None;
        }
    };

    // DHCP, the serprog socket and the one in start_dhcp().
    static RESOURCES: StaticCell<StackResources<3>> = StaticCell::new();
    let rng = Rng::new();
    let seed = u64::from(rng.random()) << 32 | u64::from(rng.random());
    let (stack, runner) = embassy_net::new(
        Interface::station(),
        // connection_task turns on DHCP.
        embassy_net::Config::default(),
        RESOURCES.init(StackResources::new()),
        seed,
    );

    spawner.spawn(connection_task(controller, stack).expect("the task is spawned once"));
    spawner.spawn(stack_task(runner).expect("the task is spawned once"));
    spawner.spawn(address_task(stack).expect("the task is spawned once"));

    static RX: ConstStaticCell<[u8; TCP_RX_BUF]> = ConstStaticCell::new([0; TCP_RX_BUF]);
    static TX: ConstStaticCell<[u8; TCP_TX_BUF]> = ConstStaticCell::new([0; TCP_TX_BUF]);
    let mut socket = TcpSocket::new(stack, RX.take(), TX.take());
    // Responses must not wait for the acknowledgement of earlier ones.
    socket.set_nagle_enabled(false);
    socket.set_keep_alive(Some(TCP_KEEP_ALIVE));
    socket.set_timeout(Some(TCP_TIMEOUT));
    Some(socket)
}

fn controller(
    wifi: WIFI<'static>,
    ssid: &str,
    password: &str,
) -> Result<WifiController<'static>, WifiError> {
    let authentication = if password.is_empty() {
        AuthenticationMethodConfig::Open
    } else {
        AuthenticationMethodConfig::Wpa2Personal(password.try_into()?)
    };
    let station = StationConfig::default()
        .with_ssid(ssid.try_into()?)
        .with_authentication(authentication);
    WifiController::new(
        wifi,
        ControllerConfig::default().with_initial_config(Config::Station(station)),
    )
}

/// Start DHCP and wake the stack: `set_config_v4()` doesn't, while any operation
/// on a socket does.
fn start_dhcp(stack: Stack<'_>) {
    let mut dhcp = DhcpConfig::default();
    dhcp.hostname = HOSTNAME.try_into().ok();
    stack.set_config_v4(ConfigV4::Dhcp(dhcp));
    TcpSocket::new(stack, &mut [0], &mut [0]).abort();
}

/// Keeps the station connected, with DHCP running while it is.
#[embassy_executor::task]
async fn connection_task(mut controller: WifiController<'static>, stack: Stack<'static>) {
    loop {
        if let Err(e) = controller.set_max_tx_power(MAX_TX_POWER) {
            log::warn!("Setting the WiFi transmit power failed: {e:?}");
        }
        match controller.connect_async().await {
            Ok(info) => {
                log::info!("WiFi connected, channel {}", info.channel);
                Timer::after(LINK_SETTLE).await;
                start_dhcp(stack);
                let reason = controller.wait_for_disconnect_async().await;
                log::warn!("WiFi disconnected: {reason:?}");
                stack.set_config_v4(ConfigV4::None);
            }
            Err(e) => log::warn!("WiFi connection failed: {e:?}"),
        }
        Timer::after(RECONNECT_DELAY).await;
    }
}

#[embassy_executor::task]
async fn stack_task(mut runner: Runner<'static, Interface>) {
    runner.run().await;
}

/// Logs the address to connect to.
#[embassy_executor::task]
async fn address_task(stack: Stack<'static>) {
    loop {
        stack.wait_config_up().await;
        if let Some(config) = stack.config_v4() {
            log::info!("serprog:ip={}:{TCP_PORT}", config.address.address());
        }
        stack.wait_config_down().await;
    }
}

/// Wait for a client. Cancel safe: a client that connects in the meantime is
/// returned by the next call.
pub async fn accept(socket: &mut TcpSocket<'_>) {
    loop {
        match socket.accept(TCP_PORT).await {
            Ok(()) => return,
            // Not idle: an earlier call that was dropped has got a client.
            Err(AcceptError::InvalidState) => match socket.state() {
                State::Established | State::CloseWait => return,
                State::SynReceived => {}
                _ => socket.abort(),
            },
            Err(e) => log::error!("TCP accept failed: {e:?}"),
        }
        Timer::after(Duration::from_millis(10)).await;
    }
}

/// Close the connection and make the socket ready for [`accept`].
pub async fn close(socket: &mut TcpSocket<'_>) {
    socket.close();
    // Whether the client gets the rest of the data is up to the client.
    let _ = with_timeout(Duration::from_secs(1), socket.flush()).await;
    socket.abort();
    // The same goes for the reset.
    let _ = with_timeout(Duration::from_secs(1), socket.flush()).await;
}
