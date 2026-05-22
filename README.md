# 🤖 Adaptive Control of Autonomous Differential-Drive Vehicle

> **NLACD – Nonlinear and Adaptive Control Design | Project 2**  
> The LNM Institute of Information Technology, Jaipur — 2025–26  
> **Course Instructor:** Dr. Bharat Verma  
> **Authors:** Shiviansh Yadav (23UEC623) · Utkarsh Kumar (23UEC637)

---

## 📋 Overview

This project presents the **design, analysis, and embedded implementation** of an **Adaptive Tracking Controller** for a differential-drive autonomous vehicle navigating in a 2D plane.

The system regulates **two states simultaneously**:
- 🧭 **Heading Angle** — controlled via MRAC / PID angle loop
- 📏 **Travelled Distance** — controlled via MRAC / PID distance loop

The robot follows a **curved arc trajectory** to a user-specified grid coordinate using sensor feedback from a wheel encoder and an MPU6050 IMU.

Two control strategies are implemented and compared:

| Strategy | Description |
|---|---|
| **PID** | Classical PID with IMC tuning (distance) + Ziegler–Nichols tuning (heading) |
| **MRAC** | Indirect Model Reference Adaptive Controller with σ-modification + Disturbance Basis Function Estimator |

Performance is evaluated using the **Integral Square Error (ISE)** metric across multiple adaptation gain settings.

---

## 🚗 The Robot

![Autonomous Differential-Drive Robot](media/car_photo.jpeg)

---

## 🏗️ System Architecture

```
┌─────────────────────────────────────────────────────────────┐
│                     Arduino (Central Controller)            │
│                                                             │
│  ┌──────────┐    ┌───────────┐    ┌───────────────────────┐│
│  │ Navigator│───▶│ Arc Path  │───▶│  Distance Controller  ││
│  │  (x, y)  │    │ Planner   │    │  (MRAC / PID)         ││
│  └──────────┘    └───────────┘    └───────────────────────┘│
│                                            │                │
│  ┌──────────┐    ┌───────────┐    ┌───────▼───────────────┐│
│  │  IMU     │───▶│  Heading  │───▶│  Heading Controller   ││
│  │ MPU6050  │    │ Estimator │    │  (MRAC / PID)         ││
│  └──────────┘    └───────────┘    └───────────────────────┘│
│                                            │                │
│  ┌──────────┐                     ┌───────▼───────────────┐│
│  │ Encoder  │────────────────────▶│   Motor Mixer         ││
│  │ (left wh)│                     │ (PWM left / right)    ││
│  └──────────┘                     └───────────────────────┘│
└─────────────────────────────────────────────────────────────┘
```

---

## 🔧 Hardware Components

| Component | Description |
|---|---|
| **Arduino** | Central microcontroller — runs control loop, reads sensors, drives motors |
| **BO DC Geared Motors (×2)** | Differential drive wheels — independently speed-controlled |
| **L298N Motor Driver** | PWM-based motor interface — protects Arduino from high current |
| **Rotary Wheel Encoder** | Counts pulses → measures distance & speed (PPR-based odometry) |
| **MPU6050 IMU** | 3-axis gyroscope + accelerometer → heading angle estimation |

### Pin Mapping (Default)

| Signal | Arduino Pin |
|---|---|
| Motor A – IN1, IN2, ENA | 9, 8, 10 |
| Motor B – IN3, IN4, ENB | 7, 6, 5 |
| Encoder CLK | 3 (interrupt) |
| Encoder DT | 2 |
| IMU (SDA/SCL) | A4 / A5 (I²C) |

---

## 📁 File Structure

```
mrac_car_test/
│
├── mrac_car_test.ino    # Main Arduino sketch — setup, loop, controller toggle
├── MRAC.h               # Indirect MRAC controller with σ-modification
├── PID.h                # PID controller (P + I + D, anti-windup, derivative on measurement)
├── Disturbance.h        # Disturbance Basis Function Estimator (bias, viscous, Coulomb)
├── Encoder.h            # Interrupt-driven wheel encoder with distance & speed estimation
├── IMU.h                # MPU6050 wrapper — yaw angle via complementary filter
├── MotorDriver.h        # H-bridge PWM motor driver with deadzone compensation
└── Navigator.h          # Grid-coordinate target calculator (distance + bearing)
```

---

## 🧠 Control Theory

### 1. Switching Between Controllers

The controller is selected **at compile time** via a preprocessor macro in `mrac_car_test.ino`:

```cpp
//#define USE_PID    // Comment OUT for MRAC (default), Uncomment for PID
```

---

### 2. Arc Trajectory Planning

Instead of pointing and driving straight, the robot drives a **circular arc** that arrives at the target coordinate while also arriving at the correct final heading.

**Key math:**

```
relativeAngle = wrap180(targetAngle - startAngle)
turnDirection = 2 × relativeAngle            (total heading sweep)
circleRadius  = straightDistance / (2 × sin(|relativeAngle|))
arcLength     = circleRadius × |turnDirection| × π/180
```

The heading target is interpolated **linearly along the arc**:

```
currentTargetAngle = startAngle + turnDirection × progress
progress = distance / arcLength   (clamped 0→1)
```

---

### 3. PID Controller (`PID.h`)

Standard discrete PID with:
- **Derivative on measurement** (avoids derivative kick on setpoint changes)
- **Anti-windup** integral clamp
- **Output low-pass filter** for smooth PWM

```
u = Kp·e + Ki·∫e dt + Kd·(-dy/dt)
```

**Tuned gains:**

| Loop | Kp | Ki | Kd | PWM Limit |
|---|---|---|---|---|
| Distance | 3.0 | 0.15 | 0.6 | 190 |
| Heading | 2.0 | 0.05 | 0.4 | 95 |

---

### 4. MRAC Controller (`MRAC.h`)

**Indirect Model Reference Adaptive Control** — the plant parameters are estimated online and used to compute the control law.

**Discrete-time plant model:**
```
y(k+1) = â·y(k) + b̂·u(k)
```

**σ-Modification adaptation law** (prevents parameter drift):
```
â  +=  γₐ · (ε_pred · y_prev  −  σ·(â − a₀))
b̂  +=  γ_b · (ε_pred · u_prev −  σ·(b̂ − b₀))
```

**Indirect MRAC control law:**
```
u = (−â·y + λ·e) / b̂
```

**Tuned parameters:**

| Loop | a₀ | b₀ | γₐ | γ_b | λ | σ | PWM Limit |
|---|---|---|---|---|---|---|---|
| Heading | 0.90 | 0.45 | 3×10⁻⁵ | 5×10⁻⁵ | 0.65 | 0.001 | 95 |
| Distance | 0.90 | 0.40 | 1.2×10⁻⁴ | 2×10⁻⁴ | 1.45 | 0.001 | 190 |

---

### 5. Disturbance Basis Function Estimator (`Disturbance.h`)

Models unmodelled disturbances as a **weighted sum of physically motivated basis functions**:

```
d̂ = w₀·φ₀ + w₁·φ₁ + w₂·φ₂
```

| Weight | Basis Function | Physical Meaning |
|---|---|---|
| w₀ | φ₀ = 1 | Constant bias (motor asymmetry, incline) |
| w₁ | φ₁ = v | Viscous / speed-proportional drag |
| w₂ | φ₂ = sign(v) | Coulomb (static) friction |

**Online weight adaptation (gradient descent):**
```
wᵢ += γ_D · e · φᵢ · dt
```

The estimate `d̂` is **added to the distance controller output** to cancel real disturbances.

---

### 6. ISE Performance Metric

Integral Square Error is accumulated in real time for both loops:

```
ISE_θ = Σ eθ²[k] · Ts      (heading error)
ISE_d = Σ ed²[k] · Ts      (distance error)
```

Both values are printed to the Serial Monitor when the robot stops.

---

## ⚙️ How to Configure & Run

### Step 1 — Set Your Target Coordinate

In `mrac_car_test.ino`, change the `Navigator` constructor argument:

```cpp
Navigator nav(2, 1);   // Target: grid coordinate (X=2, Y=1)
                       // 1 unit = 55 cm by default
```

### Step 2 — Choose Your Controller

```cpp
//#define USE_PID    // Leave commented for MRAC
                    // Uncomment for PID
```

### Step 3 — Measure & Set Track Width

Measure the distance between your two drive wheels and update:

```cpp
float trackWidth = 15.0;   // cm — MEASURE YOUR ROBOT
```

### Step 4 — Upload & Monitor

1. Upload to Arduino via Arduino IDE
2. Open Serial Monitor at **115200 baud**
3. On startup, the robot prints arc geometry calculations
4. During run, it streams real-time telemetry:

```
Target Ang:26.3 | Cur Ang:25.1 | Center Dist:12.4/87.6 | ISE_h:0.23 ISE_d:1.45 | D[bias,visc,coul]:0.012,0.003,0.008
```

5. When destination is reached, final ISE values are printed

---

## 📊 Results Summary

### 🎬 Demo Videos

**Run to coordinate (1, 2) — MRAC Controller**

https://github.com/user-attachments/assets/run_1_2.mp4

> *The robot autonomously navigates a curved arc trajectory to grid coordinate (1, 2). Watch how the MRAC heading and distance loops adapt smoothly in real time.*

---

**Run to coordinate (2, 2) — MRAC Controller**

https://github.com/user-attachments/assets/run_2_2.mp4

> *A longer arc sweep to (2, 2). The disturbance basis weights (bias, viscous, Coulomb) converge to non-zero values confirming structured disturbance cancellation.*

---

### Trajectory Tracking

- **PID:** Larger initial heading overshoot due to fixed gains not accounting for motor deadzone
- **MRAC:** Converges to the reference arc more smoothly as â, b̂ adapt in the first few seconds

### ISE vs. Adaptation Gain (γ)

| Controller | ISE_θ (Heading) | ISE_d (Distance) |
|---|---|---|
| PID (baseline) | baseline | baseline |
| MRAC (γ too low) | ≈ PID | ≈ PID |
| MRAC (γ optimal) | **< PID** | **< PID** |
| MRAC (γ too high) | > PID | > PID |

> **Key finding:** There exists an optimal adaptation gain range where MRAC with disturbance compensation outperforms the fixed-gain PID. Too-slow or too-fast adaptation both degrade performance. The σ-modification limits but does not eliminate high-gain oscillation.

### Disturbance Weight Convergence

The three disturbance basis weights converge to physically meaningful values:
- **w₀ > 0** — positive constant bias (motor asymmetry or slight incline)
- **w₁ > 0** — viscous drag coefficient
- **w₂ > 0** — Coulomb friction magnitude

---

## 📦 Dependencies

| Library | Purpose | Install via |
|---|---|---|
| `MPU6050_light` | IMU communication and angle estimation | Arduino Library Manager |
| `Wire` | I²C bus (built-in) | Built-in |
| `Arduino.h` | Core Arduino framework | Built-in |

Install `MPU6050_light` via **Arduino IDE → Tools → Manage Libraries → search "MPU6050_light"**

---

## 🔬 Module Reference

### `MRAC.h`
```cpp
MRAC mrac(a0, b0, gammaA, gammaB, lambda, pwmLimit, sigma);
mrac.reset();
float u = mrac.compute(ref, measurement, dt);
float a = mrac.getA();   // current â estimate
float b = mrac.getB();   // current b̂ estimate
```

### `PID.h`
```cpp
PID pid(Kp, Ki, Kd, pwmLimit, integralLimit);
pid.reset();
float u = pid.compute(ref, measurement, dt);
```

### `Disturbance.h`
```cpp
DisturbanceBasis distEst(gammaD, maxWeight);
distEst.reset();
float dHat = distEst.compute(error, velocity, dt);
float w0 = distEst.getW(0);   // bias weight
float w1 = distEst.getW(1);   // viscous weight
float w2 = distEst.getW(2);   // Coulomb weight
```

### `Encoder.h`
```cpp
Encoder enc(clkPin, dtPin, wheelDiameterCm, pulsesPerRev);
enc.begin();
float dist = enc.getDistance();   // cm from start
float spd  = enc.getSpeed();      // cm/s
enc.reset();
```

### `IMU.h`
```cpp
IMU imu;
imu.begin();                   // calibrates offsets (keep still for ~1s)
float angle = imu.getAngle(); // yaw in degrees, wrapped to ±180
float rate  = imu.getRate();  // deg/s
imu.resetYaw();               // re-zero heading
```

### `MotorDriver.h`
```cpp
MotorDriver motor(IN1, IN2, ENA, IN3, IN4, ENB);
motor.begin();
motor.forward(leftPWM, rightPWM);
motor.rotateLeft(pwm);
motor.rotateRight(pwm);
motor.stop();
motor.setTrim(leftScale, rightScale);  // balance wheel speeds
```

### `Navigator.h`
```cpp
Navigator nav(targetX_grid, targetY_grid);   // 1 unit = 55 cm
nav.compute(currentX_cm, currentY_cm);
float dist  = nav.targetDistance;   // cm to target
float angle = nav.targetAngle;      // degrees (0 = East, 90 = North)
```

---

## 🔮 Future Work

- [ ] Full 2D odometry for multi-waypoint navigation
- [ ] Terrain-dependent basis functions for disturbance estimator
- [ ] Obstacle avoidance using ultrasonic / IR sensors
- [ ] Closed-loop trajectory visualization via serial plotter / Bluetooth

---
