"""
===================================================
    eLSI Sprint 1 - Task 1A : PID Line Following
===================================================

Participant template.

HOW TO RUN
  1. Open the Task 1A scene in CoppeliaSim.
  2. Start the bridge:   python3 bridge_task1a.py --eval
  3. Run this file:      python3 task1a_template.py

WHAT YOU IMPLEMENT
  Only control_loop(). Everything else (connecting, receiving sensors,
  sending motor commands) is handled for you by CoppeliaClient.
  Don't Edit this file except control_loop().
  You can add helper functions if you like.

Team ID: [ XXX ]
"""

import time

from connector_task1a import CoppeliaClient

# The five line sensors, ordered left -> right across the robot.
# Each value is in [0.0, 1.0]; a higher value means the line is detected.
SENSOR_ORDER = ['left_corner', 'left', 'middle', 'right', 'right_corner']

# ── PID weights for each sensor position (negative = left, positive = right) ──
# Positions: left_corner=-2, left=-1, middle=0, right=1, right_corner=2
SENSOR_WEIGHTS = {
    'left_corner': -2.0,
    'left':        -1.0,
    'middle':       0.0,
    'right':        1.0,
    'right_corner': 2.0,
}

# ── PID gains (tune these if needed) ──
KP = 1.8    # proportional – reacts to current error
KI = 0.02   # integral     – corrects accumulated steady-state offset
KD = 0.8    # derivative   – damps oscillations / overshoots

BASE_SPEED   = 2.0   # forward speed (rad/s or CoppeliaSim units)
MAX_SPEED    = 4.0   # hard cap so the robot doesn't spin out
MAX_INTEGRAL = 2.0   # anti-windup clamp

# ── PID state (persists across calls) ──
_prev_error  = 0.0
_integral    = 0.0


def compute_error(sensors):
    """Weighted-centroid error: negative = line is left, positive = line is right."""
    weighted_sum = 0.0
    total_weight = 0.0
    for name, val in sensors.items():
        weighted_sum += SENSOR_WEIGHTS[name] * val
        total_weight += val

    if total_weight < 1e-6:
        # No sensor sees the line – keep the last known error direction
        return _prev_error

    return weighted_sum / total_weight


def control_loop(sensors):
    """Return (left_speed, right_speed) for the current sensor reading.

    `sensors` is a dict, e.g.:
        {'left_corner': 0.02, 'left': 0.41, 'middle': 0.95,
         'right': 0.05, 'right_corner': 0.01}

    Algorithm
    ---------
    1. Compute a signed line-position error via weighted centroid.
       error < 0  → line is to the LEFT  → steer left  (slow left wheel)
       error > 0  → line is to the RIGHT → steer right (slow right wheel)
    2. PID: correction = Kp*e + Ki*∫e + Kd*(Δe/Δt)
    3. Differential drive:
          left_speed  = base_speed + correction
          right_speed = base_speed - correction
    """
    global _prev_error, _integral

    error = compute_error(sensors)

    # ── Integral with anti-windup ──
    _integral += error
    _integral = max(-MAX_INTEGRAL, min(MAX_INTEGRAL, _integral))

    # ── Derivative ──
    derivative = error - _prev_error
    _prev_error = error

    # ── PID output ──
    correction = KP * error + KI * _integral + KD * derivative

    # ── Differential steering ──
    left  = BASE_SPEED + correction
    right = BASE_SPEED - correction

    # ── Clamp to [-MAX_SPEED, MAX_SPEED] ──
    left  = max(-MAX_SPEED, min(MAX_SPEED, left))
    right = max(-MAX_SPEED, min(MAX_SPEED, right))

    return left, right


def main():
    client = CoppeliaClient(host="127.0.0.1", port=50002)
    client.connect()
    print("Connected to bridge_task1a. Running... (Ctrl+C to stop)")

    last_sensors = None
    try:
        while True:
            # Pull the freshest sensor packet; reuse the last one between packets.
            sensors = client.receive_sensor_data()
            if sensors is not None:
                last_sensors = sensors
            if last_sensors is None:
                time.sleep(0.02)
                continue

            left, right = control_loop (last_sensors)
            client.send_motor_command(left, right)

            time.sleep(0.05)   # ~20 Hz control loop
    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        try:
            client.send_motor_command(0.0, 0.0)   # stop the robot
        except Exception:
            pass
        client.close()


if __name__ == "__main__":
    main()
