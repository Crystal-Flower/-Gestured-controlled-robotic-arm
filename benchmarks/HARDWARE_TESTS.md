# Hardware Verification Runbook

Run these steps on your physical hardware to measure latency, current draw, and brownout stability and save logs under `logs/`. *(Hardware wiring: not documented yet.)*

---

## 1. Prerequisites
1. Open `firmware/esp32_arm/pins_config.h`, enter your actual ESP32 board's servo GPIO pins / backend (`Direct PWM` vs `PCA9685`), and set `#define PINS_CONFIGURED 1` (the build intentionally fails until configured).
2. Power the 5 servos from an appropriate external supply with **common GND** tied to the ESP32 GND.
3. Flash `firmware/esp32_arm/esp32_arm.ino` via Arduino IDE at `115200` baud.
4. Install host Python dependencies:
   ```powershell
   pip install -r requirements.txt
   ```

---

## 2. Camera-to-PWM Latency Test (`< 45 ms` claim)
Measures: webcam capture + MediaPipe 21-landmark inference + One Euro + slew limiter + UART `0xAB` ping round-trip + ESP32 `apply_us`.
```powershell
python benchmarks/bench_latency.py --serial COM5 --frames 150
```
- Hold one hand in front of the webcam until 150 frames are captured.
- Output is saved to `logs/latency_benchmark.json`.
- **Important:** UART ACK measures camera-to-PWM-output latency. To measure full mechanical shaft motion (including servo deadband), film a hand tap and servo arm at 240 fps slow-motion and count frames.

---

## 3. Current Draw A/B Test (`35% lower current draw` claim)
Compares 20 seconds of RAW unfiltered noisy commands (Phase A) vs One Euro + slew-rate-limited commands (Phase B) on the same trajectory.
- **If an INA219 is wired** (`USE_INA219_CURRENT_SENSOR 1` in `pins_config.h`), current is logged automatically.
- **If using a bench PSU or USB current meter** (`USE_INA219_CURRENT_SENSOR 0`), watch the average mA during Phase A and Phase B and enter both values when prompted.
```powershell
python benchmarks/bench_filter_current.py --serial COM5 --duration 20
```
- Output is saved to `logs/current_ab_benchmark.json`.

---

## 4. Brownout Reset Stress Test (`no brownout resets` claim)
Runs 100 rapid multi-joint sweep cycles while monitoring ESP32 `BOOT` messages and persistent NVS `ESP_RST_BROWNOUT` counters.
```powershell
python benchmarks/bench_brownout.py --serial COM5 --cycles 100
```
- Output is saved to `logs/brownout_stress.json`.
- Passes only if `unexpected_reboots_during_run` is empty and `brownout_resets_during_run == 0`.
