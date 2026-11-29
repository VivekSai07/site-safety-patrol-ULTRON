# Fixed-camera pitch: implementation and tuning

## What is running now

The `evidence-sweep` is an **offline MuJoCo experiment**, not a B2 posture
controller. The inspection camera is rigidly attached to the simulated body;
tilting the body changes the camera view. No policy is trained, no Unitree
posture command is sent, and balancing/contact dynamics are not validated.

- `src/ultron/evidence_sweep.py`: `run_sweep()` calls the local
  `SimulatedPosture.euler(0, pitch_radians, 0)` for each pitch station. It
  captures while stationary and requests neutral, including cleanup.
  Translation is rejected while pitched; capture and pitch are rejected while
  simulated base motion is active. The `StopMove` event is a simulation record.
- `src/ultron/sim_posture.py`: the in-process mock checks its configured pitch
  limit, accepts pitch only, interpolates and calls `Simulation.place()`.
  It does not publish to DDS, emulate Unitree firmware or stabilize the robot.
- `src/ultron/mujoco_sim.py`: `Simulation.place(..., pitch_deg=...)` directly
  sets the simulated base quaternion and calls `mujoco.mj_forward()`. It is
  **not** a call to the robot's built-in controller.
- `src/ultron/sweep_contract.py`: `pitch_stations()` computes the camera
  elevations needed for overlapping height coverage, then clamps the body
  pitches. In this simulation, negative body pitch looks up and positive pitch
  looks down; verify real B2 conventions separately.
- The default simulated settle floor is 0.8 s; the code advances a simulation
  timestamp, not a measured IMU-based stability gate. It saves burst images
  and uses a sharpness-ranked subset for label decoding.

## Tune the simulation

From the team repository, use a fresh output directory:

```bash
PYTHONPATH=src MUJOCO_GL=egl python -m ultron evidence-sweep \
  --out runs/pitch-limit-15 --pitch-limit 15 --pitch-step 1.5 --pitch-interval 0.2
```

For an interactive display, use `MUJOCO_GL=glfw` and add `--viewer`. The
`--pitch-limit` option changes the magnitude of the allowed **simulated**
pitch, not the commanded angle; the default and maximum are 35°.
`--pitch-step` sets the maximum increment per interpolation step (default and
maximum 3°); `--pitch-interval` sets simulated time per step (default and
minimum 0.1 s). These control kinematic samples, not verified dynamics or a
real-time motion rate. Start with a
smaller limit and compare the saved images, `capture-manifest.json`,
`sweep-events.jsonl` and `sweep-report.json`, especially coverage gaps and
`body_neutral`. Unseen regions remain unknown. `SweepConfig` also contains
simulation-only `overlap`, `settle_s`, burst and station budgets.

## Existing Unitree interface: candidate, not integrated

Unitree's [B2 C++ SportClient](https://github.com/unitreerobotics/unitree_sdk2/blob/5ea10f3230e41c6ab62aa79f49f84afa685d84aa/include/unitree/robot/b2/sport/sport_client.hpp)
and [ROS B2 helper](https://github.com/unitreerobotics/unitree_ros2/blob/bdb68620f3c98f60fa40a0c8f0a7205b62c6b0f5/example/src/include/common/ros2_b2_sport_client.h)
declare `Euler(roll, pitch, yaw)`, a potential built-in posture interface
without training a new policy. The Python SDK's `FreeEuler(bool)` is not a
numeric pitch setter. The declaration does not establish supported pitch range,
sign, mode, response, balance, interpolation or stopping behaviour for the
actual B2 firmware. The hardware adapter is disabled. The organizer's
`unitree-mujoco` kit supplies low-level state/command topics but not the
high-level SportClient service: the local mock is **not** connected to that
simulator or to the actual Unitree API.

Do not copy the simulated 35°, 3°/step or 0.8 s to the robot. Before any
separately authorized component motion test, verify the B2-specific vendor
interface and supported posture/mode, then use an approved bounded test plan,
responsible operator, verified RC priority, independently tested watchdog and
physical E-stop. Require measured settled/stable state and a verified return
to neutral; abort or hold on safety-signal loss. Integrated deployment also
requires the full-system simulation gate and independent real-world checks.
