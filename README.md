# OMX Studio — OpenMANIPULATOR-X Pick & Pack (v0.9.0 · two robots)

Browser-based Three.js simulation of a ROBOTIS OpenMANIPULATOR-X workcell for automatic product pick-and-pack. This build adds Stage 5: motion analysis, workspace, Jacobian/singularity, monitoring, production analytics and safety/performance hardening.

## Two robots (v0.9.0)

The scene contains two identical workcells, **ROBOT A** and **ROBOT B**. Click a robot in the 3D view (or press its tab above the viewport) to select it: the control panels, telemetry, Pick & Pack controls, Teach program, event console and the bottom analysis dock then show and control that robot only. The two robots keep separate state and can run at the same time (for example A in automatic Pick & Pack while B runs a taught program). See CHANGELOG v0.9.0.

## Run on Windows

### Option A — VS Code Live Server (recommended)
1. Extract the ZIP.
2. Open the extracted `OpenManipulatorX_PickPack` folder in VS Code.
3. Install the **Live Server** extension if it is not installed.
4. Right-click `index.html` → **Open with Live Server**.

### Option B — Windows one-click launcher
Double-click `START_SIMULATION.bat`, then open `http://localhost:8000` in Chrome or Edge. Keep the command window open while using the simulator.

### Option C — Python
```bash
python -m http.server 8000
```
Open `http://localhost:8000`.

### Option D — Node.js
```bash
npx serve .
```
Open the localhost address printed in the terminal.

Do not open `index.html` with `file://`; the application uses ES modules and loads the official ROBOTIS URDF/STL resources over HTTPS.

## Stage 1 — Robot model and manual control

- Three-dimensional OpenMANIPULATOR-X workcell viewport with orbit, zoom, pan and Front/Top/Side/Perspective views.
- Attempts to load the official ROBOTIS OpenMANIPULATOR-X URDF and its STL meshes.
- The application waits for the actual arm/gripper mesh geometry before showing the `OFFICIAL URDF + STL` status. The small end-effector marker alone is not counted as a successful robot load.
- If the official assets cannot be reached, a clearly labelled dimension-based articulated preview remains visible. It is not represented as the official mesh.
- Joint 1–4 sliders and direct numeric controls, Home, Zero, Gripper Open/Close, robot opacity, motion speed, axes/grid/trail/labels.
- Live end-effector position and orientation telemetry.

## Stage 2 — Kinematics and motion

- Forward position/orientation telemetry is read from the active robot model's end-effector link.
- Inverse kinematics uses the ROBOTIS URDF joint origins, joint axes, joint limits and link offsets for the 4-DOF arm.
- Cartesian target control (XYZ, millimetres); the current solver keeps the tool horizontal (sum of shoulder/elbow/wrist pitch = 0).
- Joint-space smoothstep motion between poses.
- Joint limit, reachable-radius and table-clearance safety checks. Invalid targets are blocked and shown as a safety fault.

## Stage 3 — Pick & Pack workcell

- Infeed conveyor with moving belt slats and rollers.
- Photoelectric sensor and product queue simulation.
- Repeating product colours and 3D product meshes.
- Packing box with configurable capacity and an output shelf for completed boxes.
- Products remain attached to the robot tool during transfer and are placed into box slots.

## Stage 4 — Automatic operation

- Automatic Pick → Grip → Lift → Transfer → Place → Return sequence.
- Start, Pause, Resume, Stop and Reset.
- Step Cycle mode: executes one product cycle and pauses for inspection before the next item.
- Manual conveyor start/stop when automatic mode is not running.
- Configurable order quantity and items per box; automatic box replacement when full.
- Live packed/remaining/boxes-done counts, current box fill, cycle time, operation state, safety interlock and event log.
- Pause and Stop do not allow delayed callbacks to continue the sequence in the background; the sequence uses a frame-updated state machine.

## Stage 5 — Analysis dock (bottom panel, `js/stage5.js`)

- **MOTION**: live charts of joint position, velocity, acceleration and end-effector XYZ (20 s window), EE speed and path length, freeze, CSV export.
- **WORKSPACE**: reachable envelope sampled from joint limits + floor clearance (r–z section with live arm overlay), max reach/height, red inner dead zone, optional 3D zone in the viewport, and a target reachability test.
- **JACOBIAN**: 6×4 geometric Jacobian, singular values, manipulability, condition number, EE velocity Jv·q̇, shoulder/elbow singularity detection with warning banner and log.
- **MONITOR**: per-joint status (limit/velocity), gripper, conveyor, photo sensor, pipeline step and box slots in real time.
- **ANALYTICS**: packed total, completion %, average/min/max cycle time, boxes, throughput, faults/rejects, cycle-time chart and activity history (saved in browser localStorage, CSV export).
- **Safety/robustness**: AABB collision model of the workcell checked along every planned path and on manual joint moves (blocked with a fault), velocity/acceleration limits (2.2 rad/s, 10 rad/s²) with minimum-jerk motion, per-phase watchdog, frame-loop error guard, `RECOVER FROM FAULT` button, adaptive render quality (AUTO/HIGH/LOW) and FPS display.

Limitations: the collision model uses simplified boxes/capsules (the tool link may enter the pick zone and packing tray by design); the workspace is a sampled approximation; no motor temperature/load is shown because no hardware is connected.

## v0.6.0 — alignment with the course report (OpenMANIPULATOR-X, MATLAB GUIDE)

- **Inverse kinematics with Pitch**: analytic solution for X, Y, Z + tool pitch (Cartesian tab), two elbow solutions (UP/DOWN), AUTO picks the one closest to the current joints. Pitch is the same RPY pitch shown in telemetry (positive = tool pointing down).
- **Linear planning** (LINEAR tab): straight-line move with trapezoidal velocity profile (vmax, amax), IK on every sample, q̇ = J⁻¹·v; plots of path q/v/a and joint velocities θ̇1–θ̇4 in the TRAJECTORY tab. Trajectory is collision-checked, slowed automatically if joint speed limits would be exceeded.
- **Jacobian**: 4×4 task Jacobian (x, y, z, pitch rate), det J = −u·L1·L2·sinδ (shoulder and elbow singularity factors), inverse-velocity calculator, and the base-frame transforms 0T1…0T4 of the displayed joint frames.
- **Z origin fixed**: joint 1 is 17 mm above the floor in the URDF; the preview now includes it (joint 2 at 76.5 mm), matching d1 ≈ 77 mm in the report.
- Not copied from the report: its RPY/DH tool-frame convention (this app reports RPY of the URDF end-effector frame) and its ±90° joint limits (URDF limits are used).

## Official robot source and kinematic references

- ROBOTIS repository: https://github.com/ROBOTIS-GIT/open_manipulator
- Official OpenMANIPULATOR-X URDF: `open_manipulator_description/urdf/open_manipulator_x/open_manipulator_x.urdf`
- Official model specification: https://emanual.robotis.com/docs/en/platform/openmanipulator_x/specification/
- URDF loader documentation: https://github.com/gkjohnson/urdf-loaders

The URDF defines the 4 revolute arm joints (`joint1`–`joint4`), gripper prismatic joints, and end-effector fixed joint. The kinematics in this app uses the arm joint origins from that URDF: joint 1 offset `(0.012, 0, 0)`, joint 2 offset `(0, 0, 0.0595)`, joint 3 offset `(0.024, 0, 0.128)`, joint 4 offset `(0.124, 0, 0)`, and end-effector offset `(0.126, 0, 0)` (metres).

## Simulation scope and limitations

- This is a browser-based **visual and kinematic** simulation. It is not connected to DYNAMIXEL hardware and does not command a physical robot.
- The conveyor, sensor, products and box are simulated objects. The current safety interlock checks joint limits, reach and a simplified table-clearance envelope; it is not a full rigid-body collision/physics engine.
- The Cartesian IK currently maintains a horizontal tool orientation. Arbitrary roll/pitch/yaw IK is not implemented.
- Official ROBOTIS URDF/STL assets are loaded from GitHub at runtime, so Internet access is required for the official model. If GitHub is blocked, the preview model remains available and is labelled honestly.

## Note on the official model

The ROBOTIS `open_manipulator` repository now ships ROS 2 xacro files; the plain `.urdf` path used earlier may no longer exist, so the app falls back to the preview built from the official URDF joint dimensions. To use official STL meshes, place a converted `.urdf` and meshes locally and point `urdfUrl`/`packageBase` in `js/main.js` to them.

## License

The application source is provided for the simulation project. The official ROBOTIS robot description and mesh assets remain subject to the license and notices in the upstream `ROBOTIS-GIT/open_manipulator` repository. Keep the upstream attribution and license notices when redistributing those assets.

## v0.4.1 startup fix
The official URDF loader is imported only after the local Three.js scene, articulated preview, controls and packaging workcell have initialized. If the URDF loader or ROBOTIS asset host cannot be reached, the application should no longer remain behind the full-screen loading overlay; it displays the local preview/workcell and reports the asset warning.

## Teach & Playback (TEACH tab)
1. Open the **TEACH** tab. Press **EXAMPLE** for a ready-made pick-and-place, or teach your own: jog the robot, press **● SAVE POINT** (a MOVEJ step is added automatically), add GRIP / WAIT / MOVEL steps with **＋ ADD**.
2. Press **✓ CHECK** to verify the program, then **▶ RUN** (or **STEP** to go one step at a time). Set **LOOP ×** to repeat.
3. Press **＋ PLACE PRODUCT AT PICK POINT** if you want to run the taught pick without the SPAWN step.
4. Programs are saved automatically in the browser. Use the **Library** (SAVE / OPEN / DELETE) for several programs, or **COPY / PASTE** to share one as text.

Notes: the speed slider scales taught motions; MOVEL uses the V/A limits from the LINEAR tab; PAUSE takes effect after the current step; browser storage is per browser and is lost if site data is cleared.

## Robot model
The default robot is a custom industrial-style 4-DOF arm built from the URDF joint dimensions. To load the ROBOTIS STL meshes instead, open the page with `?official=1` (for example `http://127.0.0.1:5500/index.html?official=1`).
