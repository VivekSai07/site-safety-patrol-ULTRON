# First motion: supervised checklist for the B2 motion bridge

`scripts/b2_motion_bridge.py` is the first path from ROS (`/cmd_vel`, Nav2) to the real B2 (SportClient
`Move` / `StopMove`). **Controller priority is not verified until this checklist has passed on the robot.**
The bridge stands down by itself when it sees the remote used, but that is software reading the remote's
state. Whether the B2's own firmware lets the remote override SportClient `Move` has not been tested. Until
this checklist passes, treat every enabled bridge as able to move the robot against the operator.

Nothing in this repository has commanded the real B2 before. Unit tests (`tests/test_b2_motion_bridge.py`)
cover the decision logic with a fake SDK only.

## Before starting

- [ ] The robot is **lifted** (feet clear of the ground, on a stand), or in a clear, measured area of at
      least 3 × 3 m with nobody inside it.
- [ ] One operator holds the **remote controller** for the whole test and has used it on this robot before.
- [ ] A second person stands at the **E-stop** and can reach it at all times.
- [ ] The robot stands in sport mode, started from the remote as usual.
- [ ] The bridge runs with conservative limits (the defaults: `--max-linear 0.3 --max-yaw 0.5`).
- [ ] Nav2, explore_lite and the pipeline are **not running**. Nothing else publishes `/cmd_vel`.

## Steps

Each step has a pass condition; stop at the first that fails, press the E-stop if anything moves unexpectedly.

1. **Bridge up, not enabled.**
   `python3 scripts/b2_motion_bridge.py --iface <B2 internal eth> --domain 0`
   - Pass: `ros2 topic echo /ultron/motion/state` shows `DISABLED` within a few seconds (controller state
     arrives). `NO_CONTROLLER` means the remote's state is not seen. Fix that before going on: no enable
     is accepted without it.
2. **Nothing moves while disabled.**
   `ros2 topic pub -r 10 /cmd_vel geometry_msgs/Twist "{linear: {x: 0.1}}"` for 5 s.
   - Pass: the robot does not move; the state stays `DISABLED`. Stop the publisher.
3. **Enable.** Hands off the sticks.
   `ros2 topic pub --once /ultron/motion/enable std_msgs/Bool "{data: true}"`
   - Pass: state `ENABLED`. The robot does not move yet (no fresh command).
4. **A tiny manual command.**
   `ros2 topic pub -r 10 /cmd_vel geometry_msgs/Twist "{linear: {x: 0.1}}"` for about 2 s, then Ctrl-C.
   - Pass: the robot walks forward slowly (or steps in place when lifted), and **stops within about 0.3 s of
     the Ctrl-C** (stale-command stop). The log shows one `StopMove`.
5. **Takeover.** Start the publisher of step 4 again. While the robot moves, touch one stick.
   - Pass: the robot stops at once. The state shows `TAKEN_OVER`. The robot then obeys **only the remote**,
     although `/cmd_vel` keeps arriving. Drive it a little with the remote to confirm that nothing fights you.
     Also check the dashboard: exploration paused "by operator" (if it was running) and no goal underway.
6. **Takeover holds.** With the publisher still running, release the sticks and wait 5 s.
   - Pass: still `TAKEN_OVER`, no motion. Stop the publisher.
7. **Re-enable.** Sticks idle for at least 2 s, then send the enable of step 3 again.
   - Pass: `ENABLED`. Sending the enable within 2 s of touching a stick must be refused (the log says why).
8. **Remote falls silent.** Repeat step 4. While it moves, switch off the remote, or stop the B2 state
   stream if switching off is not safe.
   - Pass: one `StopMove` within about 0.2 s; state `NO_CONTROLLER`; no motion after.
9. **Shutdown stop.** Enable, start the publisher of step 4, then Ctrl-C the **bridge**.
   - Pass: the robot stops.
10. **Only then Nav2.** Repeat steps 3 to 5 with Nav2 driving a short goal set on the dashboard instead of
    the manual publisher, robot on the ground in the clear area. Then start exploration, with the operator
    ready to take over.

Record the outcome of every step (pass / fail, what happened) in `docs/HARDWARE_READINESS.md` before the
robot drives on its own in front of anyone.

## Unknowns this checklist settles

- **Which topic carries the remote's state on this B2.** The bridge reads it from `LowState_.wireless_remote`
  on `rt/lf/lowstate` and `rt/lowstate`, as unitree_sdk2_python's wireless-controller example does. It also
  reads `WirelessController_` on `rt/wirelesscontroller`, in case the robot publishes it. If step 1 shows
  `NO_CONTROLLER`, none of these arrive.
- **The stick deadband.** Default 0.1; a remote that drifts beyond it at rest makes every enable fail
  ("controller in use"). Raise `--deadband` a little, never above about 0.3.
- **How long the B2 keeps executing one `Move`.** The bridge repeats it at 20 Hz while commands are fresh
  and sends `StopMove` when they are not, so the robot's own timeout does not matter if `StopMove` works.
- **Whether the remote overrides SportClient in firmware** (step 5 tells only that the bridge stood down).
