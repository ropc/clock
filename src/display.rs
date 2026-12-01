use core::str::FromStr;

use chrono_tz::Tz;
use defmt::*;
use embassy_rp::{i2c, peripherals::I2C0};
use embassy_time::{Duration, Instant, Ticker};
use embedded_hal_bus::i2c::RefCellDevice;
use four_letter_phat_rs::{Dimming, FourLetterPhat};
use chrono::{DateTime, Datelike, Timelike, Weekday};

use crate::{AMBIENT_LIGHT_MAX_BRIGHTNESS_THRESHOLD, AMBIENT_LIGHT_STATE, CLOCK_STATE, ClockState, TEMPERATURE, TIMEZONE, WAKEUP_UNTIL};

type Display = FourLetterPhat<RefCellDevice<'static, &'static mut i2c::I2c<'static, I2C0, i2c::Async>>>;

// gamma2.2 corrected values for better perceived brightness
const GAMMA_22: [u8; 28] = [
    0,  0,  0,  0,  0,  0,  1,
    1,  1,  1,  2,  2,  3,  3,
    4,  4,  5,  5,  6,  7,  8,
    9,  10, 11, 12, 13, 14, 15,
];

#[derive(Debug, Format)]
enum DisplayMode {
    WifiConnecting,
    NTPSyncing,
    TimeAndDate(#[defmt(Debug2Format)] DateTime<Tz>),
    TimeAndWeather(#[defmt(Debug2Format)] DateTime<Tz>, i32),
    Blank,
}

#[embassy_executor::task]
pub async fn display_task(mut displays: [Display; 3]) -> ! {
    let timezone = Tz::from_str(TIMEZONE).expect("invalid timezone");
    let mut current_brightness = Dimming::default();
    let mut ticker = Ticker::every(Duration::from_hz(30));  // 30 fps display

    loop {
        ticker.next().await;

        // set brightness
        set_brightness(displays.each_mut(), &mut current_brightness);
        
        // draw display
        let display_mode = derive_display_mode(&timezone);
        match display_mode {
            DisplayMode::Blank =>
                set_display_blank(displays.each_mut()),
            DisplayMode::WifiConnecting =>
                set_display_wifi_connecting(displays.each_mut()),
            DisplayMode::NTPSyncing =>
                set_display_ntp_syncing(displays.each_mut()),
            DisplayMode::TimeAndDate(datetime) =>
                set_display_time_date(displays.each_mut(), datetime),
            DisplayMode::TimeAndWeather(datetime, temperature) =>
                set_display_time_weather(displays.each_mut(), datetime, temperature),
        }
    }
}

/// business logic to figure out display mode
fn derive_display_mode(timezone: &Tz) -> DisplayMode {
    match CLOCK_STATE.try_get().unwrap() {
        ClockState::PoweredOn => DisplayMode::WifiConnecting,
        ClockState::WifiConnected => DisplayMode::NTPSyncing,
        ClockState::TimeSynced(offset) => {
            let now = Instant::now().as_micros() + offset;
            let now: i64 = now.try_into().unwrap();
            let now = DateTime::from_timestamp_micros(now).unwrap()
                .with_timezone(timezone);

            let ambient_light_state = AMBIENT_LIGHT_STATE.try_get().unwrap_or_default();
            let wakeup_none_or_expired = WAKEUP_UNTIL.try_get().map_or(true, |deadline| deadline <= Instant::now());
            if ambient_light_state.is_dark_mode && wakeup_none_or_expired {
                return DisplayMode::Blank;
            }

            let temp = TEMPERATURE.try_get()
                .filter(|temp| Instant::now().duration_since(temp.last_updated) <= Duration::from_secs(60 * 15))
                .map(|t| t.temp);

            if (8..10).contains(&(now.second() % 10)) && let Some(temp) = temp {
                DisplayMode::TimeAndWeather(now, temp)
            } else {
                DisplayMode::TimeAndDate(now)
            }
        }
    }
}

fn set_brightness(displays: [&mut Display; 3], current_brightness: &mut Dimming) {
    let ambient_light_state = AMBIENT_LIGHT_STATE.try_get().unwrap_or_default();
    // LED brightness is set according to gamma table
    let normalized = ambient_light_state.light_level.min(AMBIENT_LIGHT_MAX_BRIGHTNESS_THRESHOLD) as f32 / AMBIENT_LIGHT_MAX_BRIGHTNESS_THRESHOLD as f32;
    let ideal_brightness = Dimming::from_u8(GAMMA_22[(27.0 * normalized) as usize]).unwrap_or_default();

    let next_offset = (ideal_brightness.bits() as i8 - current_brightness.bits() as i8).clamp(-1, 1);
    let next_brightness = Dimming::from_u8((current_brightness.bits() as i8 + next_offset).clamp(0, 16) as u8).unwrap_or_default();
    if *current_brightness == next_brightness {
        return;  // already correct brightness
    }

    // info!("setting brightness to {}", &next_brightness.bits());

    displays[0].set_dimming(next_brightness).unwrap();
    displays[1].set_dimming(next_brightness).unwrap();
    displays[2].set_dimming(next_brightness).unwrap();
    *current_brightness = next_brightness;
}

fn set_display_blank(displays: [&mut Display; 3]) {
    displays[0].clear_display().unwrap();
    displays[1].clear_display().unwrap();
    displays[2].clear_display().unwrap();
}

fn set_display_wifi_connecting(displays: [&mut Display; 3]) {
    // nothing besides the first decimal will have been written to
    displays[0].set_decimal(0).unwrap();
    displays[0].clear_decimal(1).unwrap();
    displays[0].clear_decimal(2).unwrap();
    displays[0].clear_decimal(3).unwrap();
    displays[1].clear_display().unwrap();
    displays[2].clear_display().unwrap();
}

fn set_display_ntp_syncing(displays: [&mut Display; 3]) {
    // nothing besides the first decimal will have been written to
    displays[0].set_decimal(0).unwrap();
    displays[0].set_decimal(1).unwrap();
    displays[0].clear_decimal(2).unwrap();
    displays[0].clear_decimal(3).unwrap();
    displays[1].clear_display().unwrap();
    displays[2].clear_display().unwrap();
}

fn set_display_time_date(displays: [&mut Display; 3], datetime: DateTime<Tz>) {
    // display time
    set_display_time(displays[0], datetime);

    // display date
    let weekday = format_weekday(datetime.weekday());
    let month = format_month(datetime.month());

    for (pos, char) in weekday.chars().chain(month.chars()).enumerate() {
        let display = if pos < 4 { &mut *displays[1] } else { &mut *displays[2] };
        display.set_digit(pos as u8 % 4, char).unwrap();
    }

    displays[2].set_digit(2, to_char(datetime.day() / 10)).unwrap();
    displays[2].set_digit(3, to_char(datetime.day() % 10)).unwrap();
}

fn set_display_time_weather(displays: [&mut Display; 3], datetime: DateTime<Tz>, temperature: i32) {
    // display time
    set_display_time(displays[0], datetime);

    // display temperature
    displays[1].clear_digit(0).unwrap();
    displays[1].set_digit(1, if temperature >= 0 { ' ' } else { '-' }).unwrap();
    displays[1].set_digit(2, to_char(temperature.unsigned_abs() / 10)).unwrap();
    displays[1].set_digit(3, to_char(temperature.unsigned_abs() % 10)).unwrap();
    displays[2].set_digit(0, ' ').unwrap();
    displays[2].set_digit(1, 'C').unwrap();
    displays[2].clear_digit(2).unwrap();
    displays[2].clear_digit(3).unwrap();
}

fn set_display_time(display: &mut Display, datetime: DateTime<Tz>) {
    display.set_digit(0, to_char(datetime.hour() / 10)).unwrap();
    display.set_digit(1, to_char(datetime.hour() % 10)).unwrap();

    display.set_digit(2, to_char(datetime.minute() / 10)).unwrap();
    display.set_digit(3, to_char(datetime.minute() % 10)).unwrap();

    if datetime.second() % 2 == 0 {
        display.set_decimal(1).unwrap();
    } else {
        display.clear_decimal(1).unwrap();
    }

    display.clear_decimal(0).unwrap();
    display.clear_decimal(2).unwrap();
    display.clear_decimal(3).unwrap();
}

fn to_char(num: u32) -> char {
    // defmt::info!("converting {} to char", num);
    match num {
        1 => '1',
        2 => '2',
        3 => '3',
        4 => '4',
        5 => '5',
        6 => '6',
        7 => '7',
        8 => '8',
        9 => '9',
        _ => '0',
    }
}

fn format_weekday(weekday: Weekday) -> &'static str {
    match weekday {
        Weekday::Sun => "Sun",
        Weekday::Mon => "Mon",
        Weekday::Tue => "Tue",
        Weekday::Wed => "Wed",
        Weekday::Thu => "Thu",
        Weekday::Fri => "Fri",
        Weekday::Sat => "Sat",
    }
}

fn format_month(month: u32) -> &'static str {
    match month {
        1 => "Jan",
        2 => "Feb",
        3 => "Mar",
        4 => "Apr",
        5 => "May",
        6 => "Jun",
        7 => "Jul",
        8 => "Aug",
        9 => "Sep",
        10 => "Oct",
        11 => "Nov",
        12 => "Dec",
        _ => "  ",
    }
}
