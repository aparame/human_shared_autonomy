# sac_calibration: TCP / table / workspace calibration (UR + ur_rtde)

Step 0 of the shared-autonomy pick-and-place stack. Produces `calibration.json`,
which the model-based controller loads at start-up to know:

- **TCP offset**: where the gripper's fingertips are relative to the flange
- **Table plane**: the table surface in the robot base frame (height + tilt)
- **Minimum TCP height** (`workspace.min_tcp_z`): lowest z the TCP may ever go
- **Workspace box** (`workspace.min/max`): x/y/z limits for every commanded target

## Build

Dependencies: CMake ≥ 3.16, a C++17 compiler, Eigen3, ur_rtde (for the real robot),
nlohmann_json (auto-downloaded if missing).

```bash
# Ubuntu: sudo apt install libeigen3-dev nlohmann-json3-dev
# ur_rtde: sudo add-apt-repository ppa:sdurobotics/ur-rtde && sudo apt install librtde librtde-dev
cmake -S . -B build              # add -DSAC_WITH_UR_RTDE=OFF for a sim-only build
cmake --build build -j
ctest --test-dir build           # math unit tests
```

## Run

```bash
# Dry run with a simulated robot + operator (no hardware needed)
./build/calibrate_workspace --sim --auto --out sim_calibration.json

# Real robot (pendant in Remote Control mode, gripper attached and CLOSED)
./build/calibrate_workspace --ip 192.168.1.10 --out calibration.json
./build/calibrate_workspace --ip 192.168.1.10 --verify        # + hover check at corners
./build/calibrate_workspace --ip 192.168.1.10 --tcp 0 0 0.174  # skip pivot if TCP is known
```

### Keyboard jogging (default)

Each keypress = one short `moveL` step (no continuous motion, so a stuck key can't run the arm away).

| Key | Motion |
|---|---|
| ↑ / ↓ | TCP +Z / −Z (base frame) |
| ← / → | TCP +Y / −Y (base frame) |
| W / S | TCP +X / −X (base frame) |
| I/K, J/L | tilt about tool x, tool y (about the current TCP) |
| U / O | spin about tool z |
| 1 … 5 | step: 0.5 mm/0.5°, 1 mm/1°, 5 mm/2°, 10 mm/5°, 25 mm/10° |
| Space | gripper: **hold = closed**, release = open |
| Enter | record point |
| X / Backspace | undo last point |
| Q / Ctrl-C | stop; recorded points stay in the progress file |
| H | help |

Practise without the robot: `./build/calibrate_workspace --sim --tcp 0 0 0.172`.
Base-frame directions depend on how the UR is mounted; check which way +X/+Y
go with a 25 mm step in free space first.
After the table is fitted, jogs below table + `--z-margin` are refused.
`--input freedrive` switches back to moving the arm by hand + Enter.

### Gripper (Space)

The Robotiq 2F is driven over its USB-RS485 adapter (Modbus RTU, slave 9,
115200 baud: the same settings as the LeRobot UR5 driver). Default port:
`/dev/serial/by-id/usb-FTDI_USB_TO_RS-485_DAWYT952-if00-port0`.

- **Hold Space = closed, release = open.** A terminal never reports key
  releases, so the tool reads the real key state through X11. Holding works
  while you press jog keys, and while the arm is moving. X11 sees the key
  globally, so Space pressed in another window also closes the gripper.
- With no X display (e.g. over SSH), or with `--gripper-toggle`, each Space
  press toggles the gripper instead.
- The status line shows `OPEN` / `CLOSED`. A point recorded with the gripper
  open during the pivot or table step gets a warning; press X to redo it.
- If the default adapter is not plugged in, the tool warns and carries on
  without a gripper. With an explicit `--gripper-port` it stops instead.
  `--no-gripper` skips it. `--sim` uses a simulated gripper.
- Don't run this at the same time as LeRobot teleop with `gripper_enabled`:
  both would open the same serial port.

### Protective stops and resuming

- **A protective stop no longer ends the run.** If the arm stops (e.g. you
  pressed into the table), the tool shows `ROBOT STOPPED` and waits. Clear
  the stop on the pendant (Unlock; after an e-stop also power on and release
  the brakes). The tool then restarts its control script, re-applies the TCP,
  and you carry on at the same point. Press Q while waiting to quit.
- **Every recorded or undone point is autosaved** to
  `<out>.progress.json` (by default `calibration.progress.json`). If the run
  ends early for any reason (Q, a crash, a lost connection), run the same
  command again. It shows what was saved and asks `Continue it? [Y/n]`.
  Finished steps are skipped, and a half-done step continues from its next
  point. `--resume` continues without asking; `--fresh` starts over.
- The progress file is deleted once `calibration.json` is written. Progress
  from a different robot IP is ignored. A `--tcp` that differs from the saved
  TCP drops the saved table and boundary points, since they were measured
  with the old TCP.
- `--sim` practice mode protective-stops too, if you push the fingertip more
  than 2 mm into the table. It "unlocks" by itself after 3 s.

## Keyboard jog (`jog`)

A plain keyboard controller for the arm and gripper, no calibration steps:

```bash
LD_LIBRARY_PATH=$HOME/.local/lib:$HOME/anaconda3/lib ./build/jog --ip 192.168.1.102
```

Same keys as above (arrows / W S move, I K J L U O rotate, 1-5 step size).
Space toggles the gripper (`--gripper-hold` for hold-to-close). It uses the
calibrated fingertip TCP from `calibration.json` and refuses jogs below the
table + z margin (`--no-floor` to allow, `--no-calib` for the controller's
TCP). **Enter prints the fingertip position** (x, y, z, tool yaw, height
above the table): put the fingertip over a block's centre to measure its
position for a scene file. Don't run it at the same time as `pick_place`.

## Pick and place (`pick_place`)

A model-based controller for the task: **block A → on top of block B → the
A+B stack → into the box**. Inputs are the object centres (base frame) and
yaws; sizes are fixed in `config/pick_place.json` (set for the 1.2 × 2.45 ×
0.7 in LEGO-like block; the box is assumed big enough to drop at its centre).
Suggested layouts, found by a search with this planner, are in
`config/scenes/layout{1,2,3}.json`. The box stays at (−440, +250) mm; all
three stay valid with any object off by ±2.5 cm / ±10°.

```bash
# 1. Plan only: checks reach, workspace and limits; prints every step
LD_LIBRARY_PATH=$HOME/.local/lib:$HOME/anaconda3/lib ./build/pick_place --ip 192.168.1.102 \
    --scene config/scene_example.json --plan-only --csv plan.csv
python3 tools/plot_trajectory.py plan.csv -o plan.png      # path, speed, accel, jerk, joint speeds

# 2. First real run: slow, gripper simulated, NO objects on the table
LD_LIBRARY_PATH=$HOME/.local/lib:$HOME/anaconda3/lib ./build/pick_place --ip 192.168.1.102 \
    --scene config/scene_example.json --speed 0.3 --no-gripper

# 3. The real thing (or give positions directly: --block-a X Y YAW --block-b X Y YAW --box X Y YAW)
LD_LIBRARY_PATH=$HOME/.local/lib:$HOME/anaconda3/lib ./build/pick_place --ip 192.168.1.102 \
    --scene config/scene_example.json --speed 0.5
```

`--sim` runs the same pipeline against a simulated arm and gripper, paced in
real time at the control rate (`--fast` to skip the pacing).

### How it works

1. **Scene model.** Table height under each object comes from the calibrated
   table plane. Obstacle tops (blocks, stack, box walls) and what hangs below
   the fingertips (a held block or stack) give one safe height per motion.
2. **Motions.** Every motion is rest-to-rest (the gripper acts only on a still
   arm), built from three overlapping 7th-order polynomial profiles: rise,
   sideways travel (with the wrist's yaw change), and fall. Each profile has
   zero velocity, acceleration *and jerk* at its ends, so the motion is
   C3-smooth. Sideways travel starts as the rise passes the safe height and
   ends as the fall passes it. The corners are rounded, the arm never stops at
   the top, and the last part of every descent is straight down. See the
   diagram in `include/sac/trajectory.hpp`.
3. **Limits.** Durations come from the linear and angular v/a/j limits. The
   path is sampled at the control rate and solved with the UR5's analytic IK
   at every sample, staying on one continuous joint branch. If joint speed,
   acceleration or jerk would exceed its limit, the motion is slowed by one
   uniform time scale, which keeps the path identical. While carrying the
   loose A+B stack, sideways acceleration is capped (`stack_horizontal_acc`)
   so the top block can't slide.
4. **Checks before anything moves.** Reachability, singularities, the
   calibrated workspace box, the elbow self-collision limit, the box fit
   (stack + open fingers), and agreement between the kinematic model and the
   controller (refuses above 15 mm).
5. **Execution.** A fixed-rate loop (`rate_hz`, default 125, minimum 60;
   real-time priority if allowed) streams `servoJ`. Every period it checks
   for protective stops, tracking error and Ctrl-C. At the end of each
   motion it holds until the arm is still. Grasps are verified with the
   Robotiq object-detection flag and the measured width. A miss stops the run.

### Steps

| # | step | |
|---|---|---|
| 1 | Open gripper | to block width + 2 × `open_clearance` |
| 2 | Approach block A | |
| 3 | Grasp block A | pads cover the upper block (tips `size_z − pad` above its bottom) |
| 4 | Carry A onto B | aligned with B's yaw; stops `approach_gap` above B's studs |
| 5 | Press A onto B | push fit: force mode, `force` N straight down, at most `speed`, never more than `overtravel` past seated; then the seated height is checked (±`seat_tolerance`) |
| 6 | Release A on B | |
| 7 | Lower around the stack | straight down with open fingers |
| 8 | Grasp the A+B stack | pads cover both blocks |
| 9 | Carry the stack into the box | gentle sideways acceleration |
| 10 | Release the stack | |
| 11 | Retreat to home | |

**Finger model.** The calibrated TCP is the fingertip with the gripper
*closed*. On the 2F-85 the fingertips swing on an arc: open, they sit higher,
and closing lowers them (by ~4.8 mm from 54.5 to 30.5 mm here). The planner
models that arc (`finger_rise_open`), places each grasp so the fingertips end
at the planned height *after* closing on the block, checks the real fingertip
height against the table in every motion and every open/close
(`min_tip_clearance`), and the simulator moves the fingers at the Robotiq
speed. `--csv` + `tools/plot_trajectory.py` plots fingertip and lowest-point
clearance to the table over time, with the gripper actions marked.

Before every motion the executor blends smoothly (septic, joint space) from
wherever the arm actually is to the motion's planned start, so a millimetre
of difference after a press never becomes a step command.

Things to check in `config/pick_place.json` before the first real run:
`stud_height` (assumed 4.5 mm; `size_z` is the body height without studs),
the box wall `height` (assumed 80 mm), and `closing_yaw_deg` (0 or 90 depending on how the gripper is
mounted; it only matters for non-square blocks and the box fit). Check
`counts_full_close` with a ruler: open/close widths assume a linear
0 → 85 mm map.

### Multi-block task (4 coloured blocks)

A scene with a `"blocks"` list runs the simpler task: pick every block in turn
and put it in its own slot of the box (or on a table spot); no stacking or
pressing. Colours are labels for the steps (the positions are the input, no
vision); blocks are picked in list order.

```jsonc
{
  "box": { "x": -0.44, "y": 0.33, "yaw_deg": 0 },
  "blocks": [
    { "color": "red",   "x": -0.50, "y": -0.02, "yaw_deg": 0 },                        // into the box
    { "color": "green", "x": -0.38, "y": -0.02, "yaw_deg": 0, "place": { "slot": 3 } }, // a given slot
    { "color": "blue",  "x": -0.50, "y": -0.14, "yaw_deg": 0, "place": { "x": -0.40, "y": -0.40 } } // table spot
  ]
}
```

By default (`box.slot_pitch` 0) every block goes to the box centre and is
**dropped**: the gripper opens with the fingertips `box.drop_height` (75 mm)
above the table and the block falls in (`drop_height` −1 lowers it onto the
floor instead). With `slot_pitch` > 0 the blocks go into a centred grid of
slots (ceil(sqrt(n)) columns; 2 × 2 for four), that far apart, numbered row by row.
Steps: open, then per block approach → grasp → carry → release, then back to
the start. The whole task uses one travel height, `clearance` above the
highest obstacle (box walls, every block where it starts and where it ends).
The planner refuses blocks closer together (or to the box wall) than the
open fingers need, and a slot used twice. Two layouts, both valid on the
current calibration:

| scene | blocks | plan time |
|---|---|---|
| `config/scenes/four_grid.json` | 2 × 2 grid, 120 mm apart; box at (−440, +330) mm | 44.0 s |
| `config/scenes/four_row.json` | a row along Y at x = −500 mm, 150 mm apart; same box | 54.0 s |

```bash
LD_LIBRARY_PATH=$HOME/.local/lib:$HOME/anaconda3/lib ./build/pick_place --ip 192.168.1.102 \
    --scene config/scenes/four_grid.json --speed 0.3
```

### Scene GUI (`tools/scene_gui.py`)

Place the blocks and the box by clicking on a grid instead of editing scene files:

```bash
LD_LIBRARY_PATH=$HOME/.local/lib:$HOME/anaconda3/lib python3 tools/scene_gui.py
```

Start it from a terminal in the repo: `pick_place` and `grid_tour` print their
progress there. It opens flipped, as seen from across the table facing
the robot (`+x` up, `+y` left). "Flip view" turns it 180° to the view from
behind the base; `--no-flip` starts there.

- **Grid.** It is centred in the calibrated workspace: cells 200 mm apart
  along robot x and 150 mm apart along y (`--pitch-x`, `--pitch-y`). On the
  current calibration that is **2 rows × 8 columns = 16 cells**:
  - rows at x −0.535 and −0.335 m;
  - columns at y −0.630, −0.480, −0.330, −0.180, −0.030, +0.120, +0.270, +0.420 m.
  Every cell plans cleanly.
- **Blocks.**
  - Click cells to place red, green, blue, yellow, in that order. That is also
    the pick order.
  - Click a block to remove it; right-click turns it 90°.
  - Cells too close to a block or to the box wall (77 mm with the open fingers)
    are greyed out and refuse clicks.
- **Box.** After the 4th block it switches to Box: click the cell where the box goes.
  - The box (outer 15 × 12 cm, `box.inner_x/inner_y` in the config) takes
    exactly one cell; the cells around it stay free. (The box-wall check uses the real
    outline of the open fingers around a block, not the 77 mm circle used between blocks.)
  - A new box has its 15 cm side along robot y (`--box-yaw 90`, the default).
    Right-click the box to turn it 90°.
- **Check plan (simulation).** Runs `pick_place --sim --plan-only` on the
  scene. No hardware is used.
- **Run pick & place on robot.** Writes `config/scenes/gui_scene.json`, asks
  for confirmation, and runs `pick_place --ip … --yes` on that scene. `Stop`
  (or Ctrl-C in the terminal) stops it.
- **Mark grid corners / every cell on table.** Runs `grid_tour`:
  1. closes the gripper;
  2. visits the 4 corner cells (or all of them), stopping each time with the
     closed fingertips 5 mm above the table (`--hover`);
  3. waits until you press Enter or `Next point` in the window, so you can mark
     the spot.
  `grid_tour` also works on its own: `./build/grid_tour --ip 192.168.1.102 --point X Y ...`.

The GUI loads `gui_scene.json` again at the next start; `Save scene…` /
`Load scene…` handle other files.

## The procedure and why each step exists

| Step | You do | Code computes | Quality gate |
|---|---|---|---|
| 1. TCP pivot | Touch one fixed sharp point with the fingertip centre from ≥ 6 orientations, changing the tilt **direction** each time, not just spinning the wrist. Keyboard: rotations turn about `--tcp-guess`, so nudge the tip back onto the point before Enter | Least squares `R_i t + p_i = q` → `t` (TCP) and `q` | residual < 1 mm, orientation spread > 10° |
| 2. Table | Touch the table with the fingertips at ≥ 5 spread-out spots (finish at 0.5 mm steps) | SVD plane fit → normal, height, tilt | **rejected & redone** if tilt > 3° or any point > 2 mm off; warns at 1° / 1 mm |
| 3. Boundary | Move the TCP to the corners of the usable area | x/y box, shrunk by `--xy-margin` | — |
| 4. Ceiling | Raise the TCP to the highest height the task needs | z max | — |
| 5. Verify (opt.) | Watch, hand on the E-stop | Robot hovers at 10 mm and 100 mm above the floor at each corner, 5 cm/s | — |

**Why the TCP comes first.** Steps 2–4 record the *TCP* position. If the TCP
offset is wrong, every table point is wrong by the same lever-arm error, and it
changes with wrist orientation. So the TCP is calibrated first and set on the
controller (`setTcp`) before anything else is touched.

**Workspace limits: TCP box first, joints second.** The controller commands
Cartesian targets, so the enforced limit is the TCP box. Joint angles are
recorded at every point and saved as a padded envelope (`--joint-pad-deg`,
default 10°). Corner joint ranges don't strictly bound every pose inside the
box, so treat the envelope as a check that IK hasn't picked a different arm
configuration (elbow flip, wrist wrap), not as the workspace.

**Why minimum z is conservative.** A slightly tilted table means "table height"
differs across the workspace. `min_tcp_z` = the *highest* point of the fitted
table over the workspace box + `--z-margin` (default 3 mm). A controller that
checks `z >= min_tcp_z` can therefore never drive the fingertips into the table
anywhere in the box. The full plane is also saved, if you later want a
position-dependent floor.

**Why the TCP sits at the fingertips.** With the TCP at the fingertip centre,
"TCP z = table z" means "fingertips touching the table". For a cube of side `s`
resting on the table, the grasp height is then `table_z + s/2` (centre of the
cube faces), clamped to `min_tcp_z`.

**Important:** `setTcp()` over RTDE only lasts while the RTDE control script
runs. The pendant's installation TCP is **not** changed. The controller must
load `calibration.json` and call `setTcp(tcp.ur_tcp_pose)` on start-up.

## Using the calibration with LeRobot PS4 teleop

`tools/sac_to_lerobot.py` converts `calibration.json` into two files that the
`lerobot-so101-ur5` UR5 robot already reads. Nothing in that checkout is edited.

```bash
~/anaconda3/envs/lerobot-ur5/bin/python tools/sac_to_lerobot.py calibration.json --out-dir lerobot_config
cd ~/lerobot-so101-ur5 && ./teleop_ps4.sh --config_path=$HOME/repos/sac_calibration/lerobot_config/ur5_ps4_calibrated.yaml
```

- `ur5_ps4_calibrated.yaml`: a copy of `configs/ur5_ps4.yaml` with
  `cartesian_min/max` set to `workspace.min/max` and software XYZ limits
  switched on. A later `--config_path` overrides the launcher's own.
- `joint_limits_sac_calibrated.yaml`: the calibrated joint envelope, intersected
  with the base task profile (`pick_and_place_on_table`), so it is never wider.
  It is widened only to keep the saved `joint_home_degrees` reachable, and that
  is printed as a warning. Wrist limits stay at the base profile by default
  because PS4 camera control rotates the wrists directly. Pass
  `--wrist-limits calibrated` to clamp them too.
- **TCP:** the box is for the calibrated fingertip TCP, but LeRobot checks bounds
  with the TCP that is active on the pendant. Set the pendant TCP to
  `tcp.ur_tcp_pose` (printed by the tool) first. The existing PS4 home was taught
  with the pendant TCP at the bare flange.
- The tool warns if the saved joint home puts the TCP outside the box (nominal
  UR5 FK). If it does, re-teach the home inside the box: startup and Square
  homing would otherwise be rejected.
- `--sim` calibrations are refused unless `--allow-sim` is given.

Tests: `USE_JAX=0 USE_FLAX=0 ~/anaconda3/envs/lerobot-ur5/bin/python -m pytest tests/test_sac_to_lerobot.py`
(`USE_JAX=0 USE_FLAX=0` because the env has `jax` installed without `ml_dtypes`, which
breaks `transformers` imports).

## Layout

```
include/sac/pose.hpp            Pose type, UR rotation-vector <-> matrix
include/sac/calibration.hpp     pivot solve, plane fit, workspace bounds (pure math)
include/sac/calibration_io.hpp  CalibrationData + JSON save/load
include/sac/robot_interface.hpp abstract robot (real or simulated)
include/sac/ur_rtde_robot.hpp   ur_rtde backend
include/sac/sim_robot.hpp       simulator: scripted dry run or keyboard practice
include/sac/keyboard_jog.hpp    discrete-step keyboard jogging (raw terminal)
src/calibrate_workspace.cpp     the interactive procedure
include/sac/gripper.hpp         Robotiq 2F (Modbus RTU) + hold-Space gripper control
include/sac/term_ui.hpp         colour, step banners, status markers
include/sac/progress.hpp        autosave / resume of an unfinished run
include/sac/ur_kinematics.hpp   UR5 forward + analytic inverse kinematics
include/sac/trajectory.hpp      smooth rest-to-rest motions, IK sampling, limit scaling
include/sac/pick_place.hpp      scene model + task planner (config/pick_place.json)
include/sac/pnp_exec.hpp        fixed-rate servo executor, grasp gripper, sim backends
src/pick_place_main.cpp         the pick_place program
src/jog_main.cpp                the jog program (keyboard controller)
src/grid_tour_main.cpp          grid_tour: visit table points and wait (for marking the grid)
tools/scene_gui.py              click-to-place grid GUI for the multi-block task
tools/plot_trajectory.py        plot a planned trajectory (--csv) for smoothness
tests/test_pick_place.cpp       kinematics, profiles, planner and execution tests
tests/test_progress.cpp         progress save/load + protective-stop recovery tests
tests/test_calibration.cpp      unit tests
tests/test_gripper.cpp          gripper protocol + hold/toggle tests
tools/sac_to_lerobot.py         calibration.json -> LeRobot UR5 PS4 config + joint limits
tests/test_sac_to_lerobot.py    tests for the converter (pytest)
```
