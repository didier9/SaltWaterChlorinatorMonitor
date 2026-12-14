# Salt Water Chlorinator Monitor

ESP8266 firmware that monitors a Calimar salt water chlorine generator (SWCG) and reports its status over WiFi.

The board piggybacks behind the chlorinator's display board. It reads the four fault indicators and the cell current, drives an external alarm blinker when something is wrong, and publishes the data to [ThingSpeak](https://thingspeak.com) and to an MQTT broker such as Home Assistant.

## Features

- Monitors four fault signals from the display board: **No Flow**, **Low Salt**, **High Salt** and **Check Cell**. These indicators blink, so the firmware latches them to avoid missing a short blink.
- Measures the cell current (analog input) and keeps a long-term average.
- Measures water temperature with a DS18B20 sensor.
- Drives an alarm output (relay or blinker) on a fault. **The alarm works even when the network is down.** WiFi, MQTT and ThingSpeak are reconnected in the background and never block the alarm.
- Uploads to ThingSpeak and publishes to MQTT at regular intervals.
- Supports over-the-air (OTA) firmware updates over WiFi.
- Has a test mode, selected by a jumper, that uploads to a separate ThingSpeak channel and MQTT topics, five times faster than normal.

## Hardware

Built on a **Wemos D1 Mini Pro** (ESP8266).

**Schematic:** [docs/Chlorinator_Monitor_v2.1_Schematic.pdf](docs/Chlorinator_Monitor_v2.1_Schematic.pdf) (Rev 2.1). It shows the monitor board and how it connects to the Calimar display board.

- The four fault signals are taken from the Calimar display board's indicator LEDs through connector T1, each through a diode.
- The cell current signal comes in on J1 and is rectified and filtered before the A0 input.
- The alarm output drives relay RLY1 through transistor Q1. The relay contacts are on J1 (ALARM 1 and ALARM 2) for an external blinker. A green LED shows normal operation.
- The DS18B20 water temperature sensor plugs into J2, a 3.5 mm jack.
- The board is powered from the display board's +5 V.

| Function | Pin | GPIO |
|---|---|---|
| Cell current (analog) | A0 | ADC0 |
| No Flow input | D0 | GPIO16 (no internal pull-up) |
| Test jumper | D1 | GPIO5 |
| DS18B20 temperature sensor | D2 | GPIO4 |
| Setup button | D3 | GPIO0 |
| Alarm relay and green "Normal" LED | D4 | GPIO2 |
| Low Salt input | D5 | GPIO14 |
| High Salt input | D6 | GPIO12 |
| Check Cell input | D7 | GPIO13 |
| Blue "Setup" LED | D8 | GPIO15 |

The fault inputs are active low. On the ESP8266, GPIO0 and GPIO2 must be pulled up and GPIO15 pulled down at power-up, with 2k to 10k resistors.

## Building

The project uses [PlatformIO](https://platformio.org). The library dependencies are listed in `platformio.ini` and are downloaded automatically.

1. Copy `include/secrets.example.h` to `include/secrets.h`.
2. Fill in your WiFi network, MQTT broker, OTA password and ThingSpeak write API keys. `secrets.h` is in `.gitignore`, so it is never committed.
3. Build and upload:

   ```sh
   pio run --target upload
   ```

   After the first upload over USB, you can update the firmware over WiFi with ArduinoOTA. The hostname is `swcg_ota`.

The serial monitor runs at 115200 baud and prints the current, temperature, alarm state and time to the next upload.

## Test mode and Setup button

- **Test jumper (D1 to GND):** uploads to the test ThingSpeak channel, prefixes all MQTT topics with `test/`, and uploads five times more often.
- **Setup button (D3), pressed while in test mode:** forces an immediate upload.

## MQTT topics

| Topic | Content |
|---|---|
| `swcg/alarm` | Alarm state (any of No Flow, Low Salt, High Salt, Check Cell) |
| `swcg/current` | Instantaneous cell current (A) |
| `swcg/average` | Average cell current (A) |
| `swcg/temperature` | Water temperature (°C) |
| `swcg/no_flow` | No Flow fault |
| `swcg/low_salt` | Low Salt fault |
| `swcg/high_salt` | High Salt fault |
| `swcg/check_cell` | Check Cell fault |
| `swcg/id` | Firmware version string |

In test mode, every topic is prefixed with `test/`, for example `test/swcg/alarm`.

## Version history

The version history is in the comment block at the top of [`src/CalimarMonitor_v2_dev.ino`](src/CalimarMonitor_v2_dev.ino).

## Author

© Didier Juges, 2022-2024
