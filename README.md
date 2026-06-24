# p1 — Single joint position control

Project 1 of building robots from scratch. The goal was small on purpose: one
joint in [MuJoCo](https://mujoco.org/) that swings to an angle I type in and
holds it there against gravity.

I'd never seen PID control and I'm bad at math, so instead of studying it I built
the formula by trial and error — change one number, watch the pendulum, change it
again — until it stopped overshooting and held. About two hours to get the
formula, another to tune `Kp`, `Ki`, `Kd`.

📺 Video: *I Built a Robot Controller Without Understanding the Math*

## Files

- `single_joint.xml` — the world: one hinge, one arm, a plain ±10 N·m torque motor. Physics only, no control.
- `control.py` — reads the joint angle, computes the torque, holds the target.
- `pid_explainer.html` — interactive page on the PID math behind it.

## Run

```bash
pip install mujoco numpy
python control.py
```

A viewer opens; the arm swings to the target and holds. **↑ / ↓** nudges the target by 15°.
