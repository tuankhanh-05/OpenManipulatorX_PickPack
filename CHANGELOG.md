# Changelog

## v0.4.0
- Rebuilt fallback robot around the official OpenMANIPULATOR-X URDF joint origins.
- Fixed official model loading validation: waits for actual STL arm/gripper meshes instead of treating the tiny end-effector marker as a loaded robot.
- Replaced the approximate 3-link IK with a 4-DOF solver based on official URDF offsets, axes and limits; tool pitch is constrained to horizontal.
- Repositioned conveyor and packing station inside the robot's reachable workspace.
- Reworked Pick & Pack as a pausable frame-driven state machine; no chained background timeouts.
- Added Step Cycle, manual conveyor control, completed-box output, box count and safety interlock status.
- Fixed product attachment/release parenting and reset handling for carried products.

## v0.4.1
- Made URDFLoader a lazy optional import so a failed URDF loader/CDN request does not block startup of the articulated preview and Pick & Pack workcell.
- Added an early global error handler that dismisses the loading overlay and displays the module/asset error.
- Kept official ROBOTIS mesh loading as an optional upgrade; preview and workcell should initialize independently.

## v0.5.0 — Stage 5
- Added analysis dock: Motion charts, Workspace, Jacobian & Singularity, Monitor, Analytics.
- Added collision/limit checking, velocity/acceleration limits, minimum-jerk motion, watchdog, fault recovery.
- Performance: telemetry throttling, 1024 shadow map, adaptive pixel ratio, FPS counter, WebGL context-loss handling.
- Workcell geometry adjusted for clearance: photo-sensor mount moved to far side of belt, low belt guides, shallow packing-tray lip.
- Fixed cartesian-move log printing success on failure.

## v0.5.1 — Pick & Pack visual/flow polish
- Continuous product stream: up to 8 products queue on the belt; belt stops when blocked and the next product is ready while the robot places (shorter cycle time).
- Gripper fingers now animate and close to the product width (no more instant jump / clipping).
- Products sit on the belt surface and seat inside the tray (no floating); tray lip and belt geometry re-tuned, collision model updated.
- Fixed conveyor not restarting after Pause/Resume.

## v0.5.2
- Fixed import map: added `three/examples/jsm/` so URDFLoader can resolve STLLoader (official ROBOTIS model load error).
- Camera near plane/min distance raised and robot preview materials made double-sided to prevent clipped/see-through base.
- Collision model tolerance 2 mm (fixes robot refusing to pick).
- Only one product on the belt at a time (next one appears after the previous is picked); belt speed 0.10 m/s.

## v0.5.3
- Added joint coordinate frames x0..x4 / y / z (DH figure convention) with a checkbox in Visual settings.
- Output conveyor carries each full box away; an empty box slides in from the feeder before the next cycle. Replaced the old static output shelf.

## v0.5.4
- Replaced the alarming 'cannot load URDF' warning with a neutral auto-hiding note; documented that ROBOTIS moved to xacro (ROS 2).

## v0.6.0
- IK with Pitch and elbow selection; Linear Planning + TRAJECTORY charts; 4x4 Jacobian, det factors, inverse velocity, frame transforms; Z origin fixed (+17 mm joint-1 height).

## v0.6.1 — Robot visual upgrade
- Rebuilt the preview robot with a CAD-style look: finned blue base ring, light-blue DYNAMIXEL-style servos with grey brackets and horn discs, aluminium extrusion shoulder link, orange elbow link, yellow plates, parallel gripper with yellow pads.
- Joint origins, axes, gripper finger offsets and end-effector frame are unchanged (kinematics, IK and Pick & Pack behave the same).
- Joint coordinate frames (x,y,z) are now off by default; enable them in Visual settings.

## v0.7.0 — Factory environment
- New `js/factory.js`: procedural factory hall (polished-concrete floor with joints, panelled walls with windows, steel trusses, duct, hanging LED lights, columns with hazard guards, storage racks, pallets with cartons, safety fence, control cabinet with stack light, wall signs, yellow safety markings and a hazard-striped platform edge).
- Warm-white lighting, light fog, tighter shadow frustum (sharper shadows).
- "Factory background" checkbox in Visual settings (turn off for the old dark scene or for low-end GPUs).

## v0.8.0 — Teach & Playback
- New `js/teach.js` and a **TEACH** tab in the Robot control panel.
- Jog in Cartesian space (X/Y/Z/Pitch buttons or arrow keys, steps 1/5/10, Shift ×5) using the existing IK, joint limits and collision checks.
- Save taught points (joint angles + pose), rename (double-click), GO / SET / delete.
- Program table with MOVEJ, MOVEL (uses the LINEAR tab V/A limits), GRIP open/close, WAIT, HOME, SPAWN; reorder, delete, insert after the selected step, LOOP ×n.
- CHECK dry-run: verifies every step (reach, joint limits, collision, singularity warning) and highlights the failing step before RUN.
- RUN / STEP / PAUSE (after the current step) / STOP; the running step is highlighted. Manual control, a fault or Pick & Pack start stops the program.
- Gripper steps pick up the nearest product and release it into the nearest free slot of the output box (box is swapped when full).
- Auto-save in the browser, in-panel program library (Save / Open / Delete), Copy / Paste as text, Undo / Redo (Ctrl+Z / Ctrl+Y). No file import/export needed.
- EXAMPLE button builds a ready-made pick-and-place program from the workcell geometry.

## v0.8.1 — Industrial robot style
- Robot restyled as an industrial 4-DOF arm: square blue base block with floor plate, rotating column, large shoulder/elbow/wrist motor housings with covers and screws, tapered blue lower and upper arms, black cable hoses with clamps, "OMX-4" arm label, grey tool flange and a rubber-padded parallel gripper.
- Kinematics unchanged (same joint origins, axes, limits, 4 DOF, gripper offsets and end-effector frame).
- ROBOTIS STL meshes no longer override the custom robot by default; add `?official=1` to the URL to load them.

## v0.9.0 — Two robots
- The cell is now duplicated: **ROBOT A** and **ROBOT B** (each = OpenManipulator-X + infeed conveyor + photo sensor + packing station), side by side on one widened factory platform.
- Both robots have the same functions and are fully independent (own joints, gripper, speed, opacity, Pick & Pack order, Teach program, Stage 5 charts/analytics/log, trail, safety state). They can run at the same time.
- **Select a robot** by clicking it (or any part of its cell) in the 3D view, or with the ROBOT A / ROBOT B tabs above the viewport. The left panel, telemetry, production/automation panel, event console, bottom analysis dock and coordinate readout switch to the selected robot; the selected robot gets a coloured base ring and a "▶" name tag. Dragging still orbits the camera.
- The tabs show each robot's live state (running / paused / fault); a fault on the other robot is echoed in the selected robot's console.
- Each robot works in its own base frame, so the same X/Y/Z, IK, Jacobian and collision numbers apply to both. Teach programs are stored per robot; the program Library is shared (save on A, open on B).
- New ALL view (default) frames both robots; FRONT / TOP / SIDE / 3D frame the selected robot. "Factory background" is global; the other visual options are per robot.
- Files changed: `js/main.js` (single robot wrapped in `createRobot()`), `index.html` (panels are templates cloned per robot), `js/stage5.js` and `js/teach.js` (per-robot mounting/storage), `js/factory.js` (wider platform), `css/style.css`.

