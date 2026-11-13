clock
===

code for a freeform circuit clock that lives on my nightstand

| front                         | back                        |
| ----------------------------- | --------------------------- |
| ![front](/assets/front.jpeg)  | ![back](/assets/back.jpeg)  |

## hardware specs
- raspberry pi pico 2w
- adafruit alphanumeric (ht16k33) displays (3x)
- apds9960 gesture sensor
- usb-c breakout

## software
- sync time with NTP, displays time as per `TIMEZONE` (chrono-tz's DST rules embedded at build time)
- ambient light auto-brightness/sleep when dark
- wake while sleeping on proximity detection

### sample build environment variables

```
NETWORK_SSID="network"
NETWORK_PASSWORD="password"
TIMEZONE="US/Eastern"
CHRONO_TZ_TIMEZONE_FILTER="${TIMEZONE}"
```

build with `cargo run`, by default uses `probe-rs` but can also use `picotool` (see `/.cargo/config.toml`)
