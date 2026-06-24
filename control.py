"""
Project 1 — Single-joint position control.
single_joint.xml is the world. THIS file is the thinking — and it's yours to write.
"""

# --- 1. imports ---
import mujoco, mujoco.viewer as viewer, numpy as np, time


# --- 2. load the world ---
model = mujoco.MjModel.from_xml_path("single_joint.xml")
data = mujoco.MjData(model)
# mujoco.mj_printData(model, data, "data_dump.txt")    # full live state


# --- 3. what you command ---
target_deg = 45
step = power_adjustment = 0

global target
target = np.radians(target_deg)

# --- 4. the controller — the part that's actually yours ---
#   one function: given the current angle + velocity, return a torque (N*m).
#   the motor clamps it to +/-10 (set in the XML).
#
#   Tier 1: return a constant torque -> watch the arm just move.
#   Tier 2: torque = Kp * error      -> it reaches toward target but sags/oscillates.
#   Tier 3: add Ki * (running sum of error) and Kd * (rate of change of error)
#           -> it reaches the target and holds, even against gravity.  <-- done
#
#   you'll need to remember state between steps: the integral (a running total)
#   and the previous error (for the derivative).

# --- 5. the loop ---
# Control the target from Keyboard
def on_key(keycode):
    global target, power_adjustment

    deg_per_key = 15
    step = power_adjustment = 1

    if keycode == 264:   target += round(np.radians(deg_per_key), 3)   # Up arrow
    elif keycode == 265: target -= round(np.radians(deg_per_key), 3)   # Down arrow

global prev_error
error_prev = 0
error_integral = 0 # integral means the total amount
dt = model.opt.timestep
power_adjustment = 1
reached = False     # have we settled within 0.1 deg of the target yet?

with mujoco.viewer.launch_passive(model, data, key_callback=on_key) as viewer:
    while viewer.is_running():
        mujoco.mj_step(model, data)

        Kp = 500
        Ki = 10
        Kd = 50

        # vel = data.qvel[0] - may be useful ?
        angle = data.qpos[0]
        error = target - angle
        
        # derivative is the rate of change (how fast something changes)
        derivative = (error - error_prev)/dt

        torque = (Kp * error) + (Ki * error_integral) + (Kd * derivative)

        if (torque >= -10 and torque <= 10):
            error_integral += error * dt

        
        data.ctrl[0] = torque

        # success latch: "reached" once we're within 0.1 deg of the target.
        # the loop keeps running and the PID keeps holding, so the arm stays
        # put against gravity instead of flopping down. it re-arms (and will
        # announce again) if a new target or a disturbance knocks it back out.
        if abs(np.degrees(error)) < 0.5:
            if not reached:
                print(f"SUCCESS — {np.degrees(angle):.4f} deg  (target {np.degrees(target):.4f})")
            reached = True
        else:
            reached = False
            print(np.degrees(angle), np.degrees(target))   # chatter only while still moving

        error_prev = error

        step += 1

        power_adjustment += 0.2

        viewer.sync()
        time.sleep(dt)

#   with mujoco.viewer.launch_passive(model, data) as viewer:
#       while viewer.is_running():
#           - read   angle = data.qpos[0],  vel = data.qvel[0]
#           - compute torque from your controller
#           - write  data.ctrl[0] = torque
#           - step   mujoco.mj_step(model, data)
#           - sync   viewer.sync()
#           - (optional) time.sleep a bit so it runs at watchable speed

