# Gesture-Controlled 5-DOF Robotic Arm & Simulation Stack

Real-time monocular hand-tracking HMI (21 MediaPipe landmarks) driving a 5-DOF PyBullet physics simulation (damped-least-squares inverse kinematics) and a serial ESP32 5-servo receiver firmware.

> **Provenance note:** Vision pipeline (`hand_tracker.py`), URDF generator (`arm_model.py`), and PyBullet simulation (`arm_sim.py`) are from the original project archive. The ESP32 servo firmware (`firmware/esp32_arm/`), unit tests (`tests/`), 100-cycle PyBullet benchmark (`logs/pybullet_100_cycles.*`), and hardware verification scripts (`benchmarks/`) were added afterwards; all new firmware and hardware benchmark code is **not tested on hardware**.

---

## Claim Verification Status

| Resume Claim | Status | Real Value / Evidence |
|---|---|---|
| 21 landmarks to 5-DOF IK | **Verified in code** | `vision/hand_tracker.py` broadcasts normalized palm `(px, py, pz)` + `grip` over UDP `5005` to `sim/arm_sim.py` (`solve_ik()` 4-pass damped-least-squares IK). *(Direct ESP32 serial uses 5-axis joint-space targets.)* |
| Distance-invariant joint angles | **Verified in code & unit tests** | 3D vector dot-product `joint_angle()` + `hand_scale()` normalization ([vision/hand_tracker.py](vision/hand_tracker.py), [tests/test_vision_math.py](tests/test_vision_math.py)) |
| Gram-Schmidt palm frame | **Verified in code & unit tests** | Orthonormal palm basis (`x_axis`, `y_axis`, `z_axis`) via cross-products & normalization -> RPY ([vision/hand_tracker.py](vision/hand_tracker.py), [tests/test_vision_math.py](tests/test_vision_math.py)) |
| One Euro + slew-rate limiting | **Verified in code & unit tests** | `OneEuroFilter` + `ArmCommander` (`180.0 deg/s` slew cap) ([vision/hand_tracker.py](vision/hand_tracker.py), [tests/test_vision_math.py](tests/test_vision_math.py)) |
| PyBullet pick-and-place (`0.90 mm` mean tracking error over 100 cycles) | **Measured (simulation)** | **0.90 mm** overall mean tracking error across **100** headless scripted cycles (`std 0.0 mm`, max step error `18.92 mm`, final error `0.02 mm`, settling time `0.1833 s`, peak grip force `9.01 N`, `0` ground collisions). See [logs/pybullet_100_cycles.log](logs/pybullet_100_cycles.log). |
| ESP32 servo firmware | **Added, not tested on hardware** | [firmware/esp32_arm/esp32_arm.ino](firmware/esp32_arm/esp32_arm.ino) + [pins_config.h](firmware/esp32_arm/pins_config.h) (pins unset by default; build fails until `pins_config.h` is configured) |
| Under 45 ms camera-to-motion latency | **not yet measured** | Benchmark script ready ([benchmarks/bench_latency.py](benchmarks/bench_latency.py)) |
| 35% lower current draw | **not yet measured** | A/B benchmark script ready ([benchmarks/bench_filter_current.py](benchmarks/bench_filter_current.py)) |
| No brownout resets | **not yet measured** | Stress script + `ESP_RST_BROWNOUT` NVS counter ready ([benchmarks/bench_brownout.py](benchmarks/bench_brownout.py)) |

---

## Measured Simulation Results (100-Cycle Headless Run)

Executed via `python benchmarks/bench_sim_100_cycles.py --cycles 100` (wall time `406.47 s`, full data in [logs/pybullet_100_cycles.json](logs/pybullet_100_cycles.json)):

| Metric | Measured Value |
|---|---|
| Cycles completed | `100` |
| Overall mean tracking error | `0.90 mm` (`std 0.0 mm`) |
| Worst single-step error | `18.92 mm` |
| Mean final positioning error | `0.02 mm` |
| Mean settling time (`5 mm` band) | `0.1833 s` |
| Mean peak grip force | `9.01 N` |
| Total ground collisions | `0` |

---

## Hardware Wiring

**Hardware wiring: not documented yet.**

All GPIO pins in [firmware/esp32_arm/pins_config.h](firmware/esp32_arm/pins_config.h) are intentionally left unset (`-1`, labelled `set before flashing`), and compilation fails with `#error` until you enter your actual board pins, servo driver backend (`SERVO_BACKEND_DIRECT_PWM` or `SERVO_BACKEND_PCA9685`), and set `#define PINS_CONFIGURED 1`.

---

## Repository Layout

```
.
├── vision/hand_tracker.py        # MediaPipe 21-landmark tracker, One Euro, Gram-Schmidt RPY, slew limiter, UDP/serial
├── sim/
│   ├── arm_model.py              # Parametric 5-DOF + gripper URDF generator
│   ├── arm_sim.py                # PyBullet physics, 4-pass DLS IK, pick-and-place, metrics
│   └── SIM_NOTES.md              # Engineering notes & simulation failure modes resolved
├── firmware/esp32_arm/
│   ├── esp32_arm.ino             # 0xAA / 0xAB binary parser, 50 Hz LEDC/PCA9685 driver, brownout & INA219 telemetry (not tested on hardware)
│   └── pins_config.h             # Unset pin config (set before flashing)
├── benchmarks/
│   ├── bench_sim_100_cycles.py   # 100-cycle headless PyBullet benchmark
│   ├── bench_latency.py          # Camera-to-PWM latency test (not tested on hardware)
│   ├── bench_filter_current.py   # Raw vs One Euro + slew current A/B test (not tested on hardware)
│   ├── bench_brownout.py         # 100-cycle ESP32 brownout stress test (not tested on hardware)
│   └── HARDWARE_TESTS.md         # Step-by-step hardware test runbook
├── tests/test_vision_math.py     # Unit tests for 3D angle invariance, Gram-Schmidt frame, One Euro, checksum
├── logs/pybullet_100_cycles.*    # Saved 100-cycle simulation benchmark outputs
└── requirements.txt
```

---

## Setup & Demo

### Python Environment
```bash
pip install -r requirements.txt
```
*(Note: on Windows, `pybullet` requires MSVC Build Tools or running inside WSL/Linux where prebuilt `manylinux` wheels are available.)*

### 1. Scripted Pick-and-Place Demo (No Camera Needed)
```bash
python sim/arm_sim.py --demo
python sim/arm_sim.py --demo --headless
```

### 2. Live Hand-Tracking Teleoperation (Two Terminals)
```bash
python sim/arm_sim.py
python vision/hand_tracker.py --serial COM5   # omit --serial for simulation-only preview
```

### 3. Unit Tests & Benchmarks
```bash
python -m unittest tests/test_vision_math.py -v
python benchmarks/bench_sim_100_cycles.py --cycles 100
```
For physical hardware benchmarks (`bench_latency.py`, `bench_filter_current.py`, `bench_brownout.py`), see [benchmarks/HARDWARE_TESTS.md](benchmarks/HARDWARE_TESTS.md).

---

## Third-Party Credits & Licenses
- **MediaPipe** (Google, Apache-2.0) — 21-landmark hand pose estimation
- **OpenCV** (Apache-2.0) — webcam capture and HUD rendering
- **PyBullet** (Erwin Coumans, zlib License) — rigid-body physics and damped-least-squares IK
- **NumPy** & **PySerial** (BSD-3-Clause)
- **One Euro Filter** — Casiez, Roussel, Vogel (*CHI 2012*)
