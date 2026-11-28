# Recording joint step responses on the real Piper (position mode)

This procedure records the closed-loop response of the Piper's joints to
step changes of the **position setpoint**: `JointCtrl` with a
`MotionCtrl_2` speed rate. The response includes the firmware's
internal trajectory/speed limiting, so it describes "what the arm does
when you send it a new joint target". It is not a raw motor plant model.

## Quick start: RViz panel

```bash
./launch_step_panel.sh            # nvidia_prime:=false qt_font_dpi:=96 on other machines
```

The script removes environment variables leaked by snap packages (they crash RViz when it is started from VS Code's terminal), unsets a `CYCLONEDDS_URI` that points to a missing file, sources ROS and the workspace, and reports the CAN state.

The **Step Response** panel is a front end for `piper_step_server`, which uses the same runner and watchdog as the CLI:

1. Choose **Simulation** or **Real robot**. Switching stops the current backend; REAL asks for confirmation.
2. Press **Connect**. The server starts the backend for that mode: MuJoCo in sim, or `start_single_piper_step_test.launch.py` on the real arm. If the right one is already running, it attaches to it instead. It refuses if the wrong kind of node is publishing on the topics: the real driver while in SIM mode, or anything except the real driver while in REAL mode. On the real arm, the CAN interface must already be up.
3. Pick a config, use **Dry run** to check it, and enter the firmware version (REAL only).
4. Press **Start**. Confirmations ("enable?", "move to base?", "start group?") appear as a yellow box with Yes/Go and No/Stop buttons. **STOP (hold position)** aborts at any time.
5. The live plot shows commanded vs. measured position of the tested joint, and the 3D view shows the measured pose. The robot model is fed from `/piper_step/joint_states`, never from `/joint_states`.
6. **Goal pose tab**: set a joint-space goal with the sliders, or use *Copy current pose* / *Zero pose*. Pick a speed (1–100%) and press **Move to goal**. While this tab is open, a transparent "Goal (ghost)" robot shows the goal in the 3D view.
   - The move uses the same watchdog as the step tests: tracking, effort, arm status and stale feedback. STOP holds the arm.
   - On the real arm the server asks for confirmation (max travel and speed) and then enables the arm.
   - Goals outside the URDF joint limits are rejected.
7. **Disable motors...** (REAL only) asks for confirmation first. The arm goes limp.

Backend output is written to `~/piper_step_data/logs/backend_<mode>.log`. Runs land in `~/piper_step_data/<timestamp>[_sim]/`, the same layout as the CLI.

## CLI tools

Tools (package `piper`):

| What | Command |
|---|---|
| Driver, safe configuration | `ros2 launch piper start_single_piper_step_test.launch.py can_port:=can0` |
| Test runner + recorder | `ros2 run piper piper_step_response --firmware <ver> [--config my.yaml]` |
| Analysis | `ros2 run piper piper_step_analyze ~/piper_step_data/<run>` |
| Test matrix | [`src/piper/config/step_tests.yaml`](../src/piper/config/step_tests.yaml) |

## What the runner guarantees, and what it doesn't

Before anything moves, the runner **refuses to start** if any of these hold:

- A target is closer than `limit_margin_deg` (10°) to a URDF joint limit.
- An amplitude is > 30° or a speed is > 100%. These hard caps live in code and can't be raised from YAML.
- There is no fresh feedback, or `arm_status` isn't normal, or a limit or communication flag is set.
- The enable service doesn't confirm that all six motors are enabled.

While running, a watchdog acts on every feedback sample (~200 Hz). It **holds the current position** at 10% speed if any of these happen:

- Feedback goes stale for more than 100 ms.
- `arm_status`, `err_code`, a limit flag or a communication flag changes.
- Any joint's |effort| exceeds `max_effort_nm`.
- The moving joint is off target by more than its step plus 3°.
- Any other joint drifts more than 2°.
- A target isn't settled to within 1° at the end of its hold time.
- The operator presses Ctrl-C.

What it does **not** do:

- **It never disables the motors.** Disabling makes the arm drop. After an abort the arm is still enabled and holding.
- It does not detect collisions with the environment beyond what the effort and tracking checks catch.
- It cannot stop the arm if the PC, CAN adapter or driver dies. Then the arm keeps its last target, and **the hardware e-stop is the emergency stop.**

The driver node also rejects any joint command that is missing a joint, is
NaN, or is outside the URDF limits. Before this port, a missing joint was silently
commanded to 0 rad.

## 0. One-time preparation

1. Build the workspace and run the unit tests:
   `colcon build && source install/setup.bash && cd src/piper && python3 -m pytest test/test_step_tools.py`
2. Read the firmware version once with the SDK, with the driver **not** running:
   ```bash
   python3 -c "from piper_sdk import C_PiperInterface_V2 as P; import time; p=P('can0'); p.ConnectPort(); time.sleep(0.2); p.SearchPiperFirmwareVersion(); time.sleep(0.5); print(p.GetPiperFirmwareVersion())"
   ```
   Firmware ≥ S-V1.6-3 matches `piper_description.urdf`, which is the limits the tools use. For older firmware, stop here and adapt `JOINT_LIMITS` in `piper/joint_utils.py`.
3. Copy `step_tests.yaml` and adapt it. **Check `base_pose_deg` in RViz first**:
   ```bash
   ros2 launch piper_description display_xacro.launch.py
   ```
   Set the sliders to the base pose and to base ± the largest amplitude for each tested joint. Look for self-collision and clearance from the table and any fixtures.
4. Rehearse the whole run in simulation. MuJoCo stands in for the driver, using the same topics:
   ```bash
   ros2 run piper_mujoco piper_mujoco_ctrl.py --ros-args \
       -p command_topic:=/joint_ctrl_single -p feedback_topic:=/joint_states_single
   ros2 run piper piper_step_response --sim --config my.yaml          # second terminal
   ros2 run piper piper_step_analyze ~/piper_step_data/<run>_sim
   ```

## 1. Setup checklist (every session)

- [ ] Arm bolted or clamped to a rigid table. Nothing within reach of the arm (~0.7 m) plus margin.
- [ ] **E-stop within reach of the operator**, and tested.
- [ ] A second person present for the first sessions.
- [ ] No payload. Gripper empty (or note the payload with `--payload`).
- [ ] Teach pendant / teach mode not active. No other process on the CAN bus. Nothing else publishing `/joint_ctrl_single` (check with `ros2 topic info /joint_ctrl_single -v`).

## 2. Bring-up

```bash
bash can_activate.sh can0 1000000
candump can0 | head            # frames must be flowing
ros2 launch piper start_single_piper_step_test.launch.py can_port:=can0
ros2 topic echo --once /arm_status     # arm_status 0, err_code 0, no flags
ros2 topic hz /joint_states_single     # ~200 Hz
```

This launch file has `auto_enable:=false` and `gripper_exist:=false`. It also has
**no** `/joint_states` remap, so RViz or joint_state_publisher can never move
the arm. The standard `start_single_piper*.launch.py` files do have that remap.

## 3. Run

```bash
ros2 run piper piper_step_response --firmware S-V1.6-3 --config my.yaml --notes "session 1"
```

1. The runner prints the schedule and waits for feedback.
2. It asks to **enable** the arm (type `yes`). It then calls `enable_srv` and checks that all motors report enabled.
3. If the arm is further than 2° from the base pose, it asks to move there slowly at 10% (type `yes`).
4. It starts `ros2 bag record` (MCAP) into `~/piper_step_data/<timestamp>/bag`.
5. For each (joint, speed) group it waits for **Enter**. Then it runs base → base±A → base for each amplitude, direction and repeat.
6. After each group it prints the peak |effort| per joint. **Use these to tighten `max_effort_nm`.** The shipped values are conservative guesses.
7. At the end it offers a slow move to `rest_pose_deg`.

**Abort:** press Ctrl-C (the arm holds), or hit the e-stop in an emergency.
After an abort the arm is **still enabled**. Move it to a safe pose before
disabling it, or support it by hand:
`ros2 service call /enable_srv piper_msgs/srv/Enable "{enable_request: false}"`.

## 4. Order of tests (increase risk slowly)

Advance to the next row only when the previous one ran without aborts and the responses look clean.

| Session | Joints | Amplitudes [°] | Speeds [%] |
|---|---|---|---|
| 1 | joint6 | 2 | 10 |
| 2 | joint6, joint5, joint4 | 2, 5 | 10, 30 |
| 3 | joint1 | 2, 5 | 10, 30 |
| 4 | joint3, then joint2 (gravity loaded) | 2, 5 | 10, 30 |
| 5 | all | 2, 5, 10 | 10, 30, 60 |
| 6 | all | 2, 5, 10, 20 | 10, 30, 60, 100 |

Rationale: the wrist joints have the least inertia and gravity load. Joint2 and joint3
carry the whole arm. Large amplitudes at 100% generate the highest
accelerations and the largest reaction forces on the mount.

## 5. Output and analysis

Each run produces `~/piper_step_data/<timestamp>/` containing:

- `bag/`: MCAP with `/joint_states_single` (feedback, CAN-timestamped), `/joint_ctrl_single` (commands), `/arm_status`, `/end_pose_stamped`, `/step_response/events` (JSON per step edge with `t_cmd`), and `/rosout`.
- `metadata.yaml`: the full matrix and safety config, firmware, payload, notes, git revision, piper_sdk version, result and abort reason, and peak efforts.

`piper_step_analyze <run>` writes `analysis/steps.csv` and one plot per group. Per step it computes:

- dead time
- 10–90% rise time
- overshoot
- 2% settling time
- steady-state error
- peak velocity and peak effort

Keep these in mind when interpreting the results:

- Feedback is de-duplicated by its CAN timestamp. The driver republishes at 200 Hz whether or not a new frame arrived. Check the `sample_rate_hz` column.
- Event times (`t_cmd`) use the PC's system clock, the same clock the SDK stamps feedback with. Dead time therefore includes ROS → driver → CAN latency.
- In position mode, rise time scales with the speed rate. At low speeds the response is rate-limited rather than a "true" step response.
