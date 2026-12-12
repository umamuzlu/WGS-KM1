# WGS KM-1 — ESP32-S3-MINI Kick Trigger & WAV Sampler

A compact piezo-triggered kick sample player with a **1.3" SH1106 OLED** display, **rotary encoder**, **UDA1334A I2S DAC** line-out audio output, **deep sleep / wake** power management, and a built-in **Wi-Fi Access Point WAV manager**.

## Features

- **Velocity-Sensitive Piezo Triggering:** ADC baseline calibration, peak capture window, retrigger lockout, sensitivity (`Thresh` & `Full Vel`) adjustment, and velocity curve scaling.
- **I2S Line-Out Audio:** Plays mono or stereo **16-bit PCM WAV** files at **44,100 Hz** (up to ~1s / ~96 KB mono in RAM) through the **UDA1334A** DAC to a 6.35mm mono line-out jack (for DI box / mixer connection) with adjustable master output volume (`10%–100%`).
- **OLED Menu & Controls:** Navigate sound selection, sensitivity, volume, AP toggle, and on-device instructions using the rotary encoder.
- **Built-in Wi-Fi WAV Manager:** Host a local setup AP (`KM1-SETUP`) at `http://192.168.4.1` to upload, list, delete WAV samples, check LittleFS usage, and read instructions from a phone or computer.
- **Deep Sleep & Wake:** Supports button-hold countdowns for shutdown (`3-2-1` starting at 3s, sleeping at 6s with `BYE`) and wake (`5s` hold).

## Pinout

| Function | GPIO | Notes |
| :--- | :---: | :--- |
| Piezo ADC | `GPIO1` | 12-bit ADC (`ADC_11db`) |
| I2S BCLK (`UDA1334A`) | `GPIO4` | Bit clock |
| I2S DIN (`UDA1334A`) | `GPIO5` | Audio data out |
| I2S WSEL (`UDA1334A`) | `GPIO6` | Word select / frame clock |
| OLED SDA | `GPIO8` | I2C data (`1.3" SH1106 128x64`) |
| OLED SCL | `GPIO9` | I2C clock (`1.3" SH1106 128x64`) |
| Encoder Button (`SW`) | `GPIO11` | Active LOW, internal pull-up, EXT0 wake |
| Encoder `DT` (B) | `GPIO12` | Rotary quadrature B |
| Encoder `CLK` (A) | `GPIO13` | Rotary quadrature A |

## WAV File Requirements

- **Format:** Uncompressed PCM WAV
- **Bit Depth:** 16-bit
- **Sample Rate:** 44,100 Hz
- **Channels:** Mono (1) or Stereo (2, mixed to mono on load)
- **Max Sample Length:** ~1 second (~96,000 bytes mono PCM)
- **Max File Count:** 16 `.wav` files in LittleFS

## Wi-Fi AP & Web Manager

- **SSID:** `KM1-SETUP`
- **Password:** `12345678`
- **URL:** `http://192.168.4.1`

Connect to the AP and open `http://192.168.4.1` in a browser to upload `.wav` files, manage stored sounds, view instructions, or turn off the AP when finished.

## Knob Controls

- **Turn:** Browse menus/files, flip guide pages, or adjust `Thresh`, `Full Vel`, and `Volume`.
- **Short Press:** Enter screen, select & audition a WAV file, enter parameter edit mode, or save.
- **Hold 2s:** Exit edit mode or return to the previous screen / Home.
- **Hold 6s (Power Off):** Countdown starts at 3s (`3 -> 2 -> 1`) and enters deep sleep at 6s (`BYE`).
- **Hold 5s (Power On):** Countdown starts at 2s and wakes the device at 5s.

## Libraries Used

- `WiFi`, `WebServer`, `LittleFS`
- `U8g2` (`U8G2_SH1106_128X64_NONAME_F_HW_I2C`)
- ESP32 `driver/i2s.h`, `esp_wifi.h`, `esp_sleep.h`

## License

This project is licensed under the **MIT License**. See the [LICENSE](LICENSE) file for details.

## Support

If you find this project useful, you can support my work here:

[![Buy Me A Coffee](https://cdn.buymeacoffee.com/buttons/v2/default-yellow.png)](https://buymeacoffee.com/umamuzlu)
