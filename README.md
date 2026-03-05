# Flight Controller

Simulated quadcopter flight controller on STM32 with FreeRTOS — built as an embedded systems portfolio project.

Since no drone hardware is available, the project simulates a full flight controller stack: IMU reading, sensor fusion, three-axis PID control, motor mixing, and failsafe logic — all running on a real microcontroller with real RTOS scheduling.

---

## Hardware

| Component | Details |
|-----------|---------|
| MCU | STM32F303RETx — Nucleo-F303RE |
| IMU | LSM6DS3 — 6-axis accelerometer + gyroscope (SPI) |
| Interface | UART terminal (keyboard RC simulation) |

---

## Features

- **State machine** — BOOT → DISARMED → ARMED → FAILSAFE → ERROR
- **IMU driver** — LSM6DS3 over SPI with DMA-ready raw read
- **Sensor fusion** — Complementary filter (gyroscope + accelerometer), Hann-style offset calibration on boot
- **3-axis PID** — Independent pitch, roll, yaw controllers with I+D terms and anti-windup
- **Motor mixing** — X-frame quadcopter layout, outputs M1–M4 in `[0.0, 1.0]`
- **RC simulation** — UART keyboard input with DMA receive and 500 ms signal-loss timeout
- **Failsafe** — Auto-triggered on RC disconnect or attitude limit breach (±70°)
- **Telemetry** — UART serial output at 10 Hz

---

## Architecture

```
┌─────────────────────────────────────────┐
│               FreeRTOS                  │
│                                         │
│  ┌──────────────────────────────────┐   │
│  │          statusTask              │   │
│  │                                  │   │
│  │  vTaskDelayUntil — 10 ms loop    │   │
│  │                                  │   │
│  │  RC_Update() ──► Flight_Update() │   │
│  │                      │           │   │
│  │              IMU read + filter   │   │
│  │              Safety check        │   │
│  │              PID × 3             │   │
│  │              Motor_Mix()         │   │
│  │              Telemetry TX        │   │
│  └──────────────────────────────────┘   │
└─────────────────────────────────────────┘
```

---

## Flight State Machine

```
        ┌────────────────────────────────┐
        ▼                                │
[BOOT] ──calibration done──► [DISARMED] ─┘
                                  │
                    arm_switch=1 + throttle<5%
                                  │
                                  ▼
                             [ARMED] ──arm_switch=0──► [DISARMED]
                                  │
                     RC lost / pitch|roll > 70°
                                  │
                                  ▼
                           [FAILSAFE] ──arm_switch=0──► [DISARMED]

[ERROR] — IMU init failed, motors stopped
```

---

## RC Keyboard Controls

| Key | Action |
|-----|--------|
| `1` / `0` | Arm / Disarm |
| `w` / `s` | Throttle +/- |
| `i` / `k` | Pitch forward / back |
| `j` / `l` | Roll left / right |
| `a` / `d` | Yaw left / right |
| `Space` | Emergency stop |

---

## Motor Mixing (X-frame)

```
    FRONT
M1(CW)  M2(CCW)
   \      /
    \    /
    /    \
   /      \
M4(CCW) M3(CW)
    BACK
```

| | M1 | M2 | M3 | M4 |
|-|----|----|----|----|
| Throttle | + | + | + | + |
| Pitch | + | + | − | − |
| Roll | + | − | + | − |
| Yaw | + | − | − | + |

---

## Project Structure

```
MilTech_Drone_C_Project/
└── MilTech_Drone_C/
    ├── Core/
    │   ├── Inc/
    │   │   ├── flight_controller.h
    │   │   ├── lsm6ds3.h
    │   │   ├── motor_mixer.h
    │   │   ├── pid.h
    │   │   └── remote_control.h
    │   └── Src/
    │       ├── main.c
    │       ├── freertos.c
    │       ├── flight_controller.c
    │       ├── lsm6ds3.c
    │       ├── motor_mixer.c
    │       ├── pid.c
    │       └── remote_control.c
    ├── Drivers/
    └── Middlewares/
```

---

## Build & Flash

**Requirements:** STM32CubeIDE 1.x

1. Clone the repository
2. `File → Open Projects from File System` → select `MilTech_Drone_C_Project`
3. Build: `Ctrl+B`
4. Flash: `Run → Debug`

---

## Dependencies

| Library | Usage |
|---------|-------|
| STM32 HAL | SPI, UART, DMA, GPIO, TIM |
| FreeRTOS | Task scheduling, queue |
| CMSIS | Cortex-M4 core support |
