# VONIX

**Real-Time Embedded Acoustic TDOA Radar on ESP32-S3**

VONIX is an assistive-tech embedded prototype that localizes incoming sound sources across a 180° field using **Time Difference of Arrival (TDOA)** normalized cross-correlation. It converts acoustic direction into instant visual and audio/haptic cues—driving a 128×64 SSD1306 OLED compass dial, directional LEDs, and distinct piezo alert tones.

A single portable C++17 DSP core (`sdl_core`) powers both an **interactive Wokwi hardware-in-the-loop simulator** and **physical dual-INMP441 I2S microphone firmware**.

---

## Demo


https://github.com/user-attachments/assets/1d73b18b-e3c4-4964-98e5-7d96cc6e4b2f


---

## System Pipeline

```text
2x INMP441 MEMS Mics (48 kHz shared I2S bus, 18 cm spacing)
   │  [or Wokwi live Angle/Noise sliders + 4 preset buttons]
   ▼
Normalized Cross-Correlation TDOA Engine (sdl_core, C++17)
   │  ±8° center deadzone | 30% confidence fail-safe cutoff
   ▼
TemporalSmoother (RAW / SMOOTH jitter suppression)
   ▼
RadarUi (400 kHz I2C OLED 180° dial + 3 LEDs + Piezo alert + Serial)
```

---

## Engineering Highlights

* **ESP-IDF 5.x/6.x I2S Driver Migration:** Modernized `Inmp441I2sSource` from the legacy `driver/i2s.h` API to the channel-based `driver/i2s_std.h` driver (`i2s_new_channel`, `i2s_channel_init_std_mode`, `i2s_channel_read`), capturing synchronized 32-bit stereo slots (24-bit audio) from two INMP441 microphones over one shared bus.
* **Non-Blocking `RadarUi` Display Driver:** Drives the SSD1306 over 400 kHz fast-mode I2C and rate-limits OLED redraws (~120 ms interval) while updating LEDs and alert tones immediately so display traffic does not stall incoming I2S audio frames.
* **Confidence Fail-Safe Under Heavy Noise:** When background noise pushes signal confidence below the `30%` safety cutoff, VONIX suppresses LEDs and alert tones (`LOW CNF`) and renders a dashed ghost ray instead of triggering misleading directional alerts.
* **Interactive Wokwi Hardware-in-the-Loop Bench:** Includes live Angle and Noise slide potentiometers, 4 one-click preset buttons (`LEFT BURST`, `CENTER`, `RIGHT BURST`, `NOISY LEFT`), a `RAW`/`SMT` slide switch to compare `TemporalSmoother` live, and a 180° OLED compass dial with `±8°` deadzone markers.

---

## Hardware Pinout (ESP32-S3 DevKitC-1)

| Subsystem | Component / Signal | ESP32-S3 GPIO | Notes |
| :--- | :--- | :---: | :--- |
| **Live Mics (I2S)** | INMP441 `SCK` (BCLK) | `4` | Shared by Left & Right mics |
| **Live Mics (I2S)** | INMP441 `WS` (LRCLK) | `5` | Left `L/R = GND`, Right `L/R = 3.3V` |
| **Live Mics (I2S)** | INMP441 `SD` (DATA) | `6` | 18 cm ear-to-ear spacing |
| **Display (I2C)** | SSD1306 `SDA` / `SCL` | `8` / `9` | Address `0x3C`, 400 kHz |
| **Visual Alerts** | Red / Yellow / Green LEDs | `12` / `13` / `14` | Left / Center / Right via 220 Ω resistors |
| **Haptic Proxy** | Piezo Buzzer | `21` | 523 Hz (L), 784 Hz (C), 1046 Hz (R); silent on `UNKNOWN` |
| **Wokwi Controls** | Angle / Noise Slide Pots | `1` / `2` | ADC1 analog inputs (simulator only) |
| **Wokwi Controls** | `RAW` / `SMT` Switch | `10` | `INPUT_PULLUP` (simulator only) |
| **Wokwi Controls** | Preset Buttons 1–4 | `15`–`18` | Left, Center, Right, Noisy (simulator only) |

---

## Build & Run

Requires [PlatformIO](https://platformio.org/) (plus the [Wokwi for VS Code](https://docs.wokwi.com/vscode/getting-started) extension for simulation).

```bash
cd esp32

# Build physical dual-INMP441 microphone firmware
pio run -e esp32-s3

# Flash to ESP32-S3 and open serial monitor
pio run -e esp32-s3 -t upload && pio device monitor

# Build interactive Wokwi radar firmware
pio run -e esp32-s3-selftest
```

To run the simulator after building `esp32-s3-selftest`, open `esp32/` in VS Code, press `F1`, and select **`Wokwi: Start Simulator`**.

---

## Attribution

Built on top of the portable `sdl_core` TDOA direction engine (`src/`) by [Sinxn-coder](https://github.com/Sinxn-coder/sound-direction). The ESP32-S3 Wokwi hardware-in-the-loop bench (`diagram.json`), 180° OLED radar interface (`RadarUi.h`, `selftest_main.cpp`), buzzer/smoother controls, and ESP-IDF 5.x/6.x `driver/i2s_std.h` driver migration were developed in `esp32/`.
