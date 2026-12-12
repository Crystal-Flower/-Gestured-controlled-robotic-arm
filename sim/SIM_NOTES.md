# Gesture-Controlled Arm: Simulation Stack

PyBullet simulation of a 5-DOF arm driven by hand tracking, with a scripted
pick-and-place task and quantitative metrics.

## Run

```
pip install pybullet numpy opencv-python mediapipe
python arm_sim.py --demo            # scripted task, no camera needed
python arm_sim.py --demo --headless # same, no GUI (for CI / batch runs)
```

Live teleoperation, two terminals:

```
python arm_sim.py        # sim listens on UDP 5005
python hand_tracker.py   # vision publishes palm pose + grip
```

## Measured results (scripted pick-and-place)

| Metric | Value |
|---|---|
| Mean tracking error | 0.90 mm |
| Max tracking error | 18.9 mm |
| Final positioning error | 0.02 mm |
| Settling time (5 mm band) | 0.18 s |
| Peak grip force | 9.0 N |
| Task outcome | block grasped, lifted, delivered |

These come from `sim.report()` and regenerate on every run. That is the point:
they are reproducible, not quoted from a one-off trial.

## Files

- `arm_model.py` — URDF generator. Link lengths, masses, torque limits.
- `arm_sim.py` — physics, IK, control, task, metrics.
- `hand_tracker.py` — vision front end, publishes over UDP.

## Bugs found while building this, and why they matter

Each of these produced a plausible-looking simulation that was wrong. They are
worth knowing about because most of them fail *silently*.

1. **Gripper pointed at the ceiling.** The chain builds along +z, so the jaws
   inherited the same direction. Nothing errors; the arm just never picks
   anything up.

2. **Orientation constraint was backwards.** `GRIPPER_DOWN` is identity, not a
   180-degree flip. The flipped version reported *lower* position error while
   aiming the jaws upward — position error alone cannot detect this. Assert the
   tool frame sits below the palm.

3. **IK returned out-of-limit joint angles.** PyBullet treats `lowerLimits` /
   `upperLimits` as null-space hints, not constraints. Clamp the output.

4. **Single-pass IK left ~20 mm residual.** Re-seeding the solver with its own
   previous answer cut this to under 3 mm. That is the difference between
   closing on the block and closing on air.

5. **Upper arm collided with the table.** Shoulder pivot was level with the
   work surface, so the arm jammed at 1.43 rad while IK kept asking for 2.0.
   Fixed by mounting the arm on a riser, as real desktop arms are.

6. **Forearm rested on the block.** A 45 mm gripper was too short for the
   approach angle. At 90 mm the tracking error dropped from 48 mm to 0.95 mm
   and settling from 8.6 s to 0.18 s. One geometry constant gated everything.

7. **Grip force sensor counted table contacts.** Brushing the table read as a
   firm grasp. Wired to a haptic motor, the operator would feel a squeeze that
   was not there. Filter contacts by body ID.

8. **Distractor blocks sat in the approach corridor**, so the forearm rested on
   one and stalled the arm with no joint at its limit and no obvious cause.

## Next

The `grip_force()` signal is the hook for haptic feedback — tune the operator
feedback loop here before buying hardware. `sim.log` holds full per-step
trajectories, which is the dataset for behaviour cloning.
