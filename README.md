# Task 1A – PID Line Follower

**e-Yantra Robotics Competition | Sprint 1**

## Objective

Implement a PID control algorithm in `task1a.py` so that a line-following robot tracks a line from start to end point inside the CoppeliaSim simulator.

---

## Repository Structure

```
Task1a/
├── task1a.py                          ← Main file (PID implementation)
├── connector_task1a.py                ← TCP communication layer (do not modify)
├── task1a_scene.ttt                   ← CoppeliaSim scene file (do not modify)
├── bridge_v1_task1a                   ← Bridge binary (macOS/Linux)
├── bridge_v1_task1a.exe               ← Bridge binary (Windows)
├── grader_public.pem                  ← Grader public key
└── coppeliasim_zmqremoteapi_client/   ← ZMQ remote API client library
```

---

## Implementation

### File Modified: `task1a.py`

The `control_loop()` function was implemented with a full PID controller. Everything else in the file was left unchanged.

### How It Works

#### 1. Error Calculation (Weighted Centroid)

The robot has 5 line sensors arranged left to right:

| Sensor | Weight |
|---|---|
| `left_corner` | -2.0 |
| `left` | -1.0 |
| `middle` | 0.0 |
| `right` | +1.0 |
| `right_corner` | +2.0 |

The error is computed as a weighted centroid of all sensor readings:

```
error = Σ(weight_i × sensor_i) / Σ(sensor_i)
```

- `error = 0` → line is centered under the robot
- `error < 0` → line is to the LEFT → steer left
- `error > 0` → line is to the RIGHT → steer right

If no sensor detects the line, the last known error is reused so the robot keeps turning in the correct direction.

#### 2. PID Controller

```
correction = Kp × error + Ki × integral + Kd × derivative
```

| Term | Gain | Role |
|---|---|---|
| Proportional | `KP = 1.8` | Reacts to current error magnitude |
| Integral | `KI = 0.02` | Corrects steady-state offset; anti-windup clamped to ±2.0 |
| Derivative | `KD = 0.8` | Damps oscillations by reacting to rate of change of error |

#### 3. Differential Drive

```
left_speed  = BASE_SPEED + correction
right_speed = BASE_SPEED - correction
```

Both speeds are clamped to `[-4.0, 4.0]`.

---

## How to Run

1. Open `task1a_scene.ttt` in CoppeliaSim.

2. Start the bridge:
   ```bash
   # macOS/Linux
   ./bridge_v1_task1a --eval

   # Windows
   bridge_v1_task1a.exe --eval
   ```

3. Run the controller:
   ```bash
   python3 task1a.py
   ```

4. Stop with `Ctrl+C` — the robot automatically receives a stop command (speed 0, 0).

---

## PID Tuning Reference

| Symptom | Fix |
|---|---|
| Oscillates / wobbles on straights | Lower `KD` or `KP` |
| Slow to react on curves | Raise `KP` |
| Gradually drifts off-center | Raise `KI` slightly |
| Overshoots and spins out | Lower `KP`, raise `KD` |
| Loses line on sharp turns | Raise `KP` |

---

## Dependencies

- [CoppeliaSim](https://www.coppeliarobotics.com/) (simulator)
- Python 3.x
- Standard library only (`socket`, `json`, `time`)
