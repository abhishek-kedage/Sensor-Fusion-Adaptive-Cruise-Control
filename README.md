# Ultrasonic Sensor Fusion & Adaptive Cruise Control

> Dual-sensor fusion with Kalman filtering for sub-3mm distance accuracy, deployed on an Arduino-based RC vehicle with real-time ACC and lane-keeping control at ~200 Hz.

**Course:** AuE6220 — Automotive Electronic Integration, Clemson University | **Tools:** Arduino (C++), MATLAB

---

## Overview

This project implements a complete autonomous driving stack on an RC vehicle platform, covering sensing, state estimation, and closed-loop control. Two ultrasonic sensors are fused using a Kalman filter to achieve accurate distance measurement, which then drives independent PID controllers for adaptive cruise control (throttle) and lane keeping (steering).

The entire control loop runs at approximately **200 Hz** on an Arduino, validated through autonomous ramp testing with 5-checkpoint track completion.

---

## Results

| Metric | Result |
|---|---|
| Distance accuracy | **< 3 mm** (20–1500 mm range) |
| Sensor fusion convergence | **600 ms → 250 ms** (57% improvement) |
| Track completion time | **12.6 seconds** |
| Checkpoints cleared | **5 / 5** |
| Control loop frequency | **~200 Hz** |

---

## System Architecture

```
HC-SR04 Sensor 1 ──┐
                    ├── Kalman Filter Fusion ──→ Distance Estimate
HC-SR04 Sensor 2 ──┘                                    │
                                              ┌─────────┴─────────┐
                                              ↓                   ↓
                                    PID Throttle           PID Steering
                                    (ACC: 30 cm gap)    (Lane keeping)
                                              ↓                   ↓
                                         Motor PWM         Servo Angle
```

---

## Sensor Calibration

Each HC-SR04 sensor was individually calibrated using linear regression against a ground-truth ruler measurement across the full operating range (20–1500 mm).

```
Calibration model:
  d_corrected = a · t_echo + b
  where t_echo = ultrasonic echo pulse width (μs)

Regression performed over 30 data points per sensor.
Residuals < 2 mm across calibrated range.
```

---

## Kalman Filter — Noise Reduction & Sensor Fusion

### Single-Sensor Noise Reduction

```
State:       x = [distance, velocity]
Measurement: z = d_raw (noisy ultrasonic reading)

Process noise covariance Q: tuned for expected vehicle dynamics
Measurement noise variance R = 8 μs  (empirically measured from static tests)

Prediction:  x̂(k|k-1) = F · x̂(k-1|k-1)
Update:      x̂(k|k)   = x̂(k|k-1) + K · (z - H · x̂(k|k-1))
```

### Dual-Sensor Fusion

Two sensors are fused using a weighted average, where the weights are derived from each sensor's estimated noise variance:

```
d_fused = (w1 · d1 + w2 · d2) / (w1 + w2)

where wi = 1 / var(sensor_i)
```

**Effect on convergence:** Single-sensor Kalman response converged in ~600 ms from initial uncertainty. Dual-sensor fusion reduced convergence time to ~250 ms — a 57% improvement — by providing more information per timestep.

---

## PID Controllers

### Adaptive Cruise Control (Throttle)

Maintains a fixed following gap of **30 cm** behind a lead obstacle.

```
Error:     e(k) = d_target - d_measured = 30 cm - d_fused
Control:   PWM_throttle = Kp·e + Ki·∫e·dt + Kd·de/dt

Tuned gains:
  Kp = 0.8
  Ki = 0.04
  Kd = 2.3

Anti-windup: integral clamped at ±saturation limit
```

### Lane Keeping (Steering)

Maintains lateral position using a front-facing lateral distance sensor.

```
Error:     e(k) = y_target - y_lateral
Control:   Servo_angle = Kp·e + Ki·∫e·dt + Kd·de/dt

Tuned gains:
  Kp = 2.0
  Ki = 0.01
  Kd = 1.8

Post-filter: Weighted average filter applied to steering output
             to suppress high-frequency oscillation from sensor noise
```

---

## Hardware Platform

| Component | Specification |
|---|---|
| Microcontroller | Arduino Uno |
| Ultrasonic sensors | HC-SR04 × 2 |
| Motor driver | L298N H-bridge |
| Steering | Standard RC servo |
| Loop frequency | ~200 Hz |
| Firmware language | C++ |

---

## Implementation Notes

- **Interrupt-based echo capture** used for both sensors to avoid blocking delays and maintain loop frequency
- **Low-pass / weighted-average filter** on steering output prevents servo hunting from noisy lateral measurements
- **Serial Plotter** used for real-time debugging of throttle, distance, and steering signals during tuning
- All PID gains tuned empirically on the physical track; derivative term filtered to reduce noise amplification


---

## References

- Welch, G. & Bishop, G., "An Introduction to the Kalman Filter," UNC Chapel Hill, 2006
- HC-SR04 Ultrasonic Distance Sensor Datasheet
