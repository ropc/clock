#![no_std]
#![no_main]

use core::{cell::RefCell, net::{Ipv4Addr, SocketAddr}};

use cyw43::{Control, JoinOptions, aligned_bytes};
use cyw43_pio::{PioSpi, RM2_CLOCK_DIVIDER};
use defmt::*;
use embassy_executor::Spawner;
use embassy_futures::{join::{join, join3}};
use embassy_net::{Config, IpAddress, Stack, StackResources, dns::DnsQueryType, tcp::TcpSocket, udp::PacketMetadata};
use embassy_rp::{
    bind_interrupts, clocks::RoscRng, dma, gpio::{Level, Output}, i2c::{self, I2c}, peripherals::{DMA_CH0, I2C0, PIO0}, pio::{self, Pio}, watchdog::Watchdog,
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, watch::Watch};
use embassy_time::{Delay, Duration, Instant, Ticker, Timer };
use embedded_hal_bus::i2c::RefCellDevice;
use minimq::{Buffers, ConfigBuilder, QoS, Session, SubscriptionOptions, TopicFilter};
use periph::chips::light::Apds9960Full;
use four_letter_phat_rs::FourLetterPhat;
use sntpc::{NtpContext, get_time};
use sntpc_net_embassy::UdpSocketWrapper;
use sntpc_time_embassy::EmbassyTimestampGenerator;
use embassy_net::udp::UdpSocket;
use thiserror::Error;
use static_cell::StaticCell;

use crate::display::display_task;

use {defmt_rtt as _, panic_probe as _};

mod display;

const NETWORK_SSID: &str = env!("NETWORK_SSID");
const NETWORK_PASSWORD: &str = env!("NETWORK_PASSWORD");
const TIMEZONE: &str = env!("TIMEZONE");
const MQTT_USER: &str = env!("MQTT_USER");
const MQTT_PASSWORD: &str = env!("MQTT_PASSWORD");
const MQTT_SERVER: &str = env!("MQTT_SERVER");
const MQTT_WEATHER_TOPIC: &str = "/home/weather";
const MQTT_RECONNECT_DELAY: Duration = Duration::from_secs(3);
const NTP_SERVER: &str = "pool.ntp.org";
const NTP_SYNC_DELAY: Duration = Duration::from_secs(60 * 60 * 12);  // 12 hours in seconds
const AMBIENT_LIGHT_DISPLAY_ON_THRESHOLD: u16 = 80;
const AMBIENT_LIGHT_DISPLAY_OFF_THRESHOLD: u16 = 30;
const AMBIENT_LIGHT_MAX_BRIGHTNESS_THRESHOLD: u16 = 1_000;
const PROXIMITY_THRESHOLD: u8 = 170;

bind_interrupts!(struct Irqs {
    PIO0_IRQ_0 => pio::InterruptHandler<PIO0>;
    DMA_IRQ_0 => dma::InterruptHandler<DMA_CH0>;
    I2C0_IRQ => i2c::InterruptHandler<I2C0>;
});

static I2C_STATIC_CELL: StaticCell<I2c<'static, I2C0, i2c::Async>> = StaticCell::new();
static I2C_REF_CELL: StaticCell<RefCell<&mut I2c<'static, I2C0, i2c::Async>>> = StaticCell::new();
static CLOCK_STATE: Watch<CriticalSectionRawMutex, ClockState, 1> = Watch::new_with(ClockState::PoweredOn);
static AMBIENT_LIGHT_STATE: Watch<CriticalSectionRawMutex, AmbientLightState, 2> = Watch::new();
static WAKEUP_UNTIL: Watch<CriticalSectionRawMutex, Instant, 1> = Watch::new();
static TEMPERATURE: Watch<CriticalSectionRawMutex, Temperature, 1> = Watch::new();

#[derive(Debug, Format, Clone, Copy)]
struct Temperature {
    temp: i32,
    last_updated: Instant,
}

#[derive(Debug, Format, Clone, Copy, PartialEq, Eq)]
struct AmbientLightState {
    light_level: u16,
    is_dark_mode: bool,
}

impl Default for AmbientLightState {
    fn default() -> Self {
        AmbientLightState {
            light_level: u16::MAX,
            is_dark_mode: false
        }
    }
}

#[derive(Debug, Format, Clone, Copy)]
enum ClockState {
    PoweredOn,
    WifiConnected,
    TimeSynced(u64),  // stores offset
}

impl ClockState {
    fn is_synced(&self) -> bool {
        match self {
            ClockState::PoweredOn | ClockState::WifiConnected => false,
            ClockState::TimeSynced(_) => true,
        }
    }
}

#[derive(Error, Debug, Format)]
enum AppError {
    #[error("Empty DNS response")]
    EmptyDns,
    #[error("DNS error")]
    DnsError(embassy_net::dns::Error),
    #[error("NTP sync error")]
    NTP(&'static str),
    #[error(transparent)]
    MinimqConfig(#[from] minimq::ConfigError),
    #[error(transparent)]
    TcpConnect(#[from] embassy_net::tcp::ConnectError),
    // #[error(transparent)]
    // Tcp(#[from] embassy_net::tcp::Error),
    #[error(transparent)]
    Minimq(#[from] minimq::Error<embassy_net::tcp::Error>),
    #[error("error parsing MQTT payload")]
    TempParseError,
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    // To make flashing faster for development, you may want to flash the firmwares independently
    // at hardcoded addresses, instead of baking them into the program with `include_bytes!`:
    //     probe-rs download ./cyw43-firmware/43439A0.bin --binary-format bin --chip RP235x --base-address 0x10100000
    //     probe-rs download ./cyw43-firmware/43439A0_clm.bin --binary-format bin --chip RP235x --base-address 0x10140000
    // let fw = unsafe { core::slice::from_raw_parts(0x10100000 as *const u8, 230321) };
    // let clm = unsafe { core::slice::from_raw_parts(0x10140000 as *const u8, 4752) };

    let fw = aligned_bytes!("../cyw43-firmware/43439A0.bin");
    let clm = aligned_bytes!("../cyw43-firmware/43439A0_clm.bin");
    let nvram = aligned_bytes!("../cyw43-firmware/nvram_rp2040.bin");

    let pwr = Output::new(p.PIN_23, Level::Low);
    let cs = Output::new(p.PIN_25, Level::High);
    let mut pio = Pio::new(p.PIO0, Irqs);
    let spi = PioSpi::new(
        &mut pio.common,
        pio.sm0,
        // SPI communication won't work if the speed is too high, so we use a divider larger than `DEFAULT_CLOCK_DIVIDER`.
        // See: https://github.com/embassy-rs/embassy/issues/3960.
        RM2_CLOCK_DIVIDER,
        pio.irq0,
        cs,
        p.PIN_24,
        p.PIN_29,
        dma::Channel::new(p.DMA_CH0, Irqs),
    );

    static STATE: StaticCell<cyw43::State> = StaticCell::new();
    let state = STATE.init(cyw43::State::new());
    let (net_device, mut control, runner) = cyw43::new(state, pwr, spi, fw, nvram).await;
    unwrap!(spawner.spawn(cyw43_task(runner)));

    control.init(clm).await;
    control
        .set_power_management(cyw43::PowerManagementMode::PowerSave)
        .await;

    let config = Config::dhcpv4(Default::default());
    // debug!("default dhcpv4 config: {}", config);
    let mut rng = RoscRng;
    let seed = rng.next_u64();

    // Init network stack
    static RESOURCES: StaticCell<StackResources<5>> = StaticCell::new();
    let (stack, runner) = embassy_net::new(
        net_device,
        config,
        RESOURCES.init(StackResources::new()),
        seed,
    );

    unwrap!(spawner.spawn(net_task(runner)));
    unwrap!(spawner.spawn(network_task(control, stack)));

    let scl = p.PIN_1;
    let sda = p.PIN_0;

    let i2c = I2C_STATIC_CELL.init(I2c::new_async(p.I2C0, scl, sda, Irqs, Default::default()));
    let i2c_ref_cell = I2C_REF_CELL.init(RefCell::new(i2c));

    let mut delay = Delay {};
    let sensor = Apds9960Full::new(RefCellDevice::new(i2c_ref_cell), 0x39, &mut delay).unwrap();
    let displays = [
        FourLetterPhat::new(RefCellDevice::new(i2c_ref_cell), 0x70).unwrap(),
        FourLetterPhat::new(RefCellDevice::new(i2c_ref_cell), 0x72).unwrap(),
        FourLetterPhat::new(RefCellDevice::new(i2c_ref_cell), 0x71).unwrap(),
    ];

    unwrap!(spawner.spawn(display_task(displays)));
    unwrap!(spawner.spawn(human_interface_task(sensor)));

    // reset after 5 if this crashes
    let mut watchdog = Watchdog::new(p.WATCHDOG);
    watchdog.start(Duration::from_secs(5));
    loop {
        // duration here resets the watchdog timeout to the given duration, not increment the counter
        watchdog.feed(Duration::from_secs(5));
        Timer::after_secs(1).await;
    }
}

#[embassy_executor::task]
async fn cyw43_task(
    runner: cyw43::Runner<'static, cyw43::SpiBus<Output<'static>, PioSpi<'static, PIO0, 0>>>,
) -> ! {
    runner.run().await
}

#[embassy_executor::task]
async fn net_task(mut runner: embassy_net::Runner<'static, cyw43::NetDriver<'static>>) -> ! {
    runner.run().await
}

#[embassy_executor::task]
async fn network_task(mut control: Control<'static>, stack: Stack<'static>) {
    let mut connection_fut = async || {
        loop {
            info!("attempting to join network {}", NETWORK_SSID);
            while let Err(err) = control
                .join(NETWORK_SSID, JoinOptions::new(NETWORK_PASSWORD.as_bytes()))
                .await
            {
                info!("join failed: {:?}", err);
                Timer::after_secs(1).await;
            }
    
            info!("waiting for link...");
            stack.wait_link_up().await;
    
            info!("waiting for DHCP...");
            stack.wait_config_up().await;
    
            // And now we can use it!
            info!("Stack is up!");
            CLOCK_STATE.sender().send(ClockState::WifiConnected);
    
            join(stack.wait_link_down(), stack.wait_config_down()).await;
            info!("connection dropped");
        }
    };

    let ntp_fut = async || {
        // info!("ticker now: {}, sync_delay {}", Instant::now(), NTP_SYNC_DELAY);
        let mut ticker = Ticker::every(NTP_SYNC_DELAY);
        
        loop {
            stack.wait_config_up().await;
            info!("ntp sync");

            let result = ntp_sync(&stack).await;
            let is_clock_synced = CLOCK_STATE.try_get().is_some_and(|cs| cs.is_synced());

            // retry in 1 second if time not synced
            if result.is_err() && !is_clock_synced {
                // ticker.reset_at(Instant::now() - NTP_SYNC_DELAY + Duration::from_secs(1));
                Timer::after_secs(1).await;
                continue;
            }

            // wait until next sync tick
            ticker.next().await;
        }
    };

    let mqtt_fut = async || {
        loop {
            stack.wait_config_up().await;
            info!("connecting to mqtt server");
            match subscribe_mqtt(&stack).await {
                Ok(_) => (),
                Err(err) => {
                    warn!("mqtt error: {}. retrying to subscribe in {}", err, MQTT_RECONNECT_DELAY);
                    Timer::after(MQTT_RECONNECT_DELAY).await;
                }
            }
        }
    };

    join3(connection_fut(), ntp_fut(), mqtt_fut()).await;
}

///
/// will continue running until disconnect
async fn subscribe_mqtt(stack: &Stack<'_>) -> Result<(), AppError> {
    let mqtt_rx = &mut [0u8; 128];
    let mqtt_tx = &mut [0u8; 256];
    let tcp_rx = &mut [0u8; 256];
    let tcp_tx = &mut [0u8; 256];

    let ip = resolve_dns(MQTT_SERVER, &stack).await?;

    let mut session = Session::new(
        ConfigBuilder::new(Buffers::new(mqtt_rx, mqtt_tx))
            .auth(MQTT_USER, MQTT_PASSWORD.as_bytes())?
            .client_id("rust-clock")?,
    );

    let mut socket = TcpSocket::new(*stack, tcp_rx, tcp_tx);
    socket.connect((ip, 1883)).await?;
    let mut mqtt_conn = session.connect(socket).await?;

    mqtt_conn.subscribe(&[
        TopicFilter::new(MQTT_WEATHER_TOPIC)
            .options(SubscriptionOptions::default().maximum_qos(QoS::AtLeastOnce))
        ], &[])
        .await?;

    loop {
        match mqtt_conn.recv().await {
            Ok(message) => match message.topic() {
                MQTT_WEATHER_TOPIC => {
                    let temp = str::from_utf8(message.payload())
                        .map_err(|_| AppError::TempParseError)?
                        .parse()
                        .map_err(|_| AppError::TempParseError)?;
                    info!("received /home/weather temp: {} C", temp);

                    TEMPERATURE.sender().send(Temperature {
                        temp: temp,
                        last_updated: Instant::now(),
                    });
                },
                _ => (),
            },
            Err(err) => {
                return Err(err.into())
            },
        }
    }
}

async fn resolve_dns(domain: &str, stack: &Stack<'_>) -> Result<Ipv4Addr, AppError> {
    let result = stack
        .dns_query(domain, DnsQueryType::A)
        .await
        .map_err(|e: embassy_net::dns::Error| AppError::DnsError(e))
        .and_then(|resp| if resp.is_empty() {
                Err(AppError::EmptyDns)
            } else {
                let IpAddress::Ipv4(addr) = resp[0];
                Ok(addr)
            });
    match result {
        Ok(addr) => Ok(addr),
        Err(err) => {
            warn!("failed to resolve ntp server ip: {}", err);
            Err(AppError::NTP("failed to resolve ntp server ip"))
        }
    }
}

async fn ntp_sync(stack: &Stack<'_>) -> Result<(), AppError> {
    let mut rx_meta = [PacketMetadata::EMPTY; 16];
    let mut rx_buffer = [0; 4096];
    let mut tx_meta = [PacketMetadata::EMPTY; 16];
    let mut tx_buffer = [0; 4096];

    let mut socket = UdpSocket::new(*stack, &mut rx_meta, &mut rx_buffer, &mut tx_meta, &mut tx_buffer);
    socket.bind(123).unwrap();
    let socket = UdpSocketWrapper::from(socket);

    let ntp_context = NtpContext::new(EmbassyTimestampGenerator::default());

    let addr = resolve_dns(NTP_SERVER, stack).await?;
    let result = get_time(SocketAddr::from((addr, 123)), &socket, ntp_context).await;

    match result {
        Ok(time) => {
            info!("time is {}", time);
            CLOCK_STATE.sender().send(ClockState::TimeSynced(time.offset().try_into().expect("ntp offset should be positive")));
            Ok(())
        },
        Err(e) => {
            error!("ntp error: {}", e);
            match CLOCK_STATE.try_get() {
                Some(ClockState::TimeSynced(_)) => Ok(()),
                _ => Err(AppError::NTP("failed ntp sync")),
            }
        },
    }
}

#[embassy_executor::task]
async fn human_interface_task(mut sensor: Apds9960Full<RefCellDevice<'static, &'static mut I2c<'static, I2C0, i2c::Async>>>) {
    // sensor.enable_gesture(true).unwrap();
    // sensor.enable_gesture_interrupt(true).unwrap();
    unwrap!(sensor.enable_proximity(true));
    
    // proximity config explanation:
    //  ldrive: 0   == 100mA (max)
    //  pgain:  3   == 8x gain
    //  ppulse: 16  == 16 pulses
    //  pplen:  2   == 16us pulse length
    unwrap!(sensor.configure_proximity_led(0, 3, 16, 2));

    // gesture config explanation
    //  ggain, gdrive, gpulse, gplen:   same as proximity
    //  gwtime:         5                   == 22.4ms wait between gesture detection cycles
    //  gpenth, gexth:  PROXIMITY_THRESHOLD == proximity threshold to enable/disable gesture detection
    // unwrap!(sensor.enable_gesture(true));
    // unwrap!(sensor.configure_gesture(3, 0, 16, 2, 5, PROXIMITY_THRESHOLD, PROXIMITY_THRESHOLD));

    // ALS config explanation:
    //  atime:  219 == 103ms    integration time ("exposure" time)
    //      not using a longer time bc the sensor will run each proximity, gesture, and ALS engines in
    //      sequence in a loop. to keep proximity values from getting too stale, limiting this to 103ms
    //  again:  3   == 64x      gain
    unwrap!(sensor.configure_als(219, 3));

    let mut wakeup_signaled = false;
    let mut ticker = Ticker::every(Duration::from_millis(50));

    loop {
        ticker.next().await;

        // let mut gesture_data_buf = [(0, 0, 0, 0); 32];

        let proximity_data = sensor.proximity().ok();
        let light_data = sensor.color_clear().ok();
        // let gesture_data = sensor.gesture_fifo_level()
        //     .and_then(|level| sensor.read_gesture_fifo(if level >= 10 { &mut gesture_data_buf } else { &mut []}));

        // info!("proximity data: {}\tlight data: {},\tgesture_data: {} count: {}", proximity_data, light_data, gesture_data, [gesture_data_buf[0], gesture_data_buf[9]]);
        info!("proximity data: {}\tlight data: {}", proximity_data, light_data);

        if let Some(value) = proximity_data {
            if value > PROXIMITY_THRESHOLD && !wakeup_signaled {
                WAKEUP_UNTIL.sender().send(Instant::now() + Duration::from_secs(3));
                wakeup_signaled = true;
            }
            if value < PROXIMITY_THRESHOLD && wakeup_signaled {
                wakeup_signaled = false;
            }
        }

        if let Some(new_light_level) = light_data {
            let current_state = AMBIENT_LIGHT_STATE.try_get().unwrap_or_default();

            let new_state = AmbientLightState {
                light_level: new_light_level,
                is_dark_mode: (new_light_level < AMBIENT_LIGHT_DISPLAY_OFF_THRESHOLD || current_state.is_dark_mode)
                    && !(new_light_level > AMBIENT_LIGHT_DISPLAY_ON_THRESHOLD),
            };

            if new_state != current_state {
                AMBIENT_LIGHT_STATE.sender().send(new_state);
            }
        }
    }
}
