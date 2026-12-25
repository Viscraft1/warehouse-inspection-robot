# Saved warehouse map simulation (ROS 2 Humble / Gazebo Fortress)

The default map is `maps/real/map_20261016_154335.yaml` (2026-10-16).
Both YAML and PGM are stored in Git; no SSH connection or physical robot is needed.
Readable map aliases are now available: `maps/real/cangkumap.yaml` is the
2026-10-16 warehouse map with its matching shelf mask; `maps/real/labmap.yaml`
is the laboratory map saved on 2026-10-19 at 16:15:54. Timestamped originals
are retained. To run the laboratory instead of the unchanged default:

```bash
bash simulation/warehouse/start.sh maps/real/labmap.yaml
```

Do not reuse warehouse shelf masks or waypoint coordinates on `labmap`.
The driving regression accepts either map: with no shelf mask, it checks a
0.30 m circle against known free map cells (walls and unknown cells forbidden).
Goals must be chosen for the selected map; the default test goal is warehouse-specific.

### Laboratory bend tracking

`labmap` and its original `map_20261019_161554` use Nav2 Regulated Pure Pursuit
directly, with a fixed 0.25 m lookahead, curvature/obstacle speed regulation,
collision checking, and acceleration-limited heading alignment. This avoids
switching repeatedly between DWB path-tangent scoring and RotationShim chord
alignment at the laboratory's tight bends. It differs from the earlier 0.35 m
warehouse RPP trial below; it is not enabled for the warehouse or real touchscreen.
Forward limit stays 0.24 m/s. `nav_params()` defaults to the unchanged DWB profile
so the real navigation entry does not silently inherit the simulation change.

Ordinary lab `Nav2 Goal` navigation uses `lab_navigation.xml`: costmap clearing,
wait and collision-checked backup remain available, but the automatic 1.57 rad
recovery spin is removed. This does not prohibit a necessary heading change
at a genuine corner or final goal. Other navigation actions keep their defaults.
The driving report samples commands/poses at 5 Hz and counts direction reversals
while the robot is nearly stationary, rather than checking goal success alone.
On 2026-10-19 the reported stall was captured near `(0.657, -0.044, -1.715 rad)`
with goal `(5.041485, -1.568249)`, alternating rotation commands and repeated
progress-check failures. After restoring a nearby start pose/heading, the goal
succeeded in 30.4 s. Full return to `(4.2, -0.2)` and repeat outward navigation
succeeded in 50.2 / 50.5 s. All three had zero recoveries, zero measured nearly-
stationary rotation-direction reversals and no sampled 0.30 m clearance violations.
Eleven simulation checks and five physical-config isolation checks passed.
These are static-scene regression results, not a guarantee for every possible
goal, dynamic obstacle, or physical robot.

To repeat the full laboratory bend after starting `labmap`, with domain 84 and
localhost isolation set, run these goals sequentially (do not send RViz goals
concurrently):

```bash
python3 simulation/warehouse/test_corner_drive.py /tmp/lab-upper.json 4.2 -0.2
python3 simulation/warehouse/test_corner_drive.py /tmp/lab-lower.json 5.041485 -1.568249
python3 simulation/warehouse/test_corner_drive.py /tmp/lab-return.json 4.2 -0.2
```

On a separate Ubuntu 22.04 x86_64/ARM64 computer, first install ROS 2 Humble,
then install the dependencies below and clone the repository:

```bash
sudo apt update
sudo apt install ros-humble-ros-gz ros-humble-nav2-bringup ros-humble-nav2-rotation-shim-controller ros-humble-nav2-regulated-pure-pursuit-controller ros-humble-diagnostic-updater ros-humble-rviz2 python3-pil python3-yaml xvfb x11vnc xfwm4 mesa-utils libgl1-mesa-dri
git clone git@gitee.com:su_hang159/warehouse-inspection-robot.git
mkdir -p "$HOME/.vnc"
x11vnc -storepasswd "$HOME/.vnc/warehouse_sim.pass"
```

Windows needs an Ubuntu VM or WSL2 with the above ROS/Gazebo environment;
cloning the repository alone does not install a simulator. A VNC viewer on that
same computer connects to `127.0.0.1`, port `5901`, using the password set above.

Run in a desktop terminal on the Ubuntu computer with ROS/Gazebo installed:

```bash
cd warehouse-inspection-robot
bash simulation/warehouse/start.sh
```

Connect the VNC viewer to the Ubuntu computer on port **5901**. The dedicated
password file is `$HOME/.vnc/warehouse_sim.pass`; if absent, the launcher uses the
existing `/etc/.vnc/passwd`. Set the dedicated password interactively with
`x11vnc -storepasswd "$HOME/.vnc/warehouse_sim.pass"` after creating `$HOME/.vnc`.
Password files are private machine configuration and must not be committed.
This separate software-rendered display avoids the board's native
display driver; the existing desktop on port 5900 is unaffected. The virtual
desktop remains available after stopping ROS; it uses a local-only X server.

To open the Gazebo 3D window as well:

```bash
bash simulation/warehouse/start.sh maps/real/map_20261016_154335.yaml gui:=true
```

The source YAML/PGM stays unchanged. Occupied pixels are extruded into 1 m walls;
this is a planar reconstruction, not a measured 3D model. Gray 205 unknown pixels
are preserved as unknown in the generated simulation map. A clear spawn near the
map origin is selected automatically, and AMCL starts with that known pose.

The exact occupied rectangles are combined into one mesh with explicit normals
to reduce scene startup overhead; occupied/free boundaries are not rounded or resized.

## Shelf keepout zones

The user's two black shelf bands are preserved in
`maps/real/map_20261016_154335_shelves_annotation.png`. Their independent mask is
`map_20261016_154335_keepout.yaml` / `.pgm` in the same directory.
White mask cells are unrestricted; black cells are forbidden. The original
localization YAML/PGM and Gazebo laser geometry are not painted over.

When a map has a matching `<map-name>_keepout.yaml`, the simulation loads it
automatically in **both global and local costmaps** using Nav2's KeepoutFilter.
The generated mask adds only a 0.05 m raster safety margin to the physical shelf
geometry. Both costmaps run `keepout_filter` followed by `inflation_layer`, so
Nav2 applies the 0.30 m robot radius and 0.55 m cost falloff exactly once. The
inflation layer is removed from the earlier plugin list to avoid duplicate work.
This also lets footprint-based turn/recovery collision checks use physical
shelf geometry instead of a mask already expanded by the entire robot radius.
The source mask stays binary and unchanged; real aisle widths need hardware checks.
The same mask is displayed in RViz, along with the Navigation 2 panel.
These changes apply to this isolated simulation only, not the real robot launcher.

To regenerate after painting black shelf regions on an unscaled copy of the map:

```bash
python3 simulation/warehouse/make_keepout.py maps/real/map_20261016_154335.yaml maps/real/map_20261016_154335_shelves_annotation.png
bash simulation/warehouse/start.sh
```

Stop the existing simulation before restarting it. With the simulation active,
the following read-only integration check queries both costmaps and requests a
path between opposite sides of the upper shelf. It checks that the planner
detours instead of crossing either shelf; it does not drive the robot.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=84 ROS_LOCALHOST_ONLY=1
python3 simulation/warehouse/test_keepout_navigation.py
```

For an actual driving regression (only on the isolated simulator), the following
goals run through the left shelf end, first to the lower-right aisle, then back
into the middle aisle. Do not send other RViz goals during this test:

```bash
python3 simulation/warehouse/test_corner_drive.py /tmp/corner-out.json 11.35 -0.86
python3 simulation/warehouse/test_corner_drive.py /tmp/corner-in.json 11.21 1.52
```

An optional final argument specifies the goal yaw in radians, for example
`0.015 0.125 1.57079632679` requests a 90-degree heading at the initial spawn.
The normal 0.30 rad goal-heading tolerance still applies; this is not a precision
angle calibration. Do not run the planning-only check concurrently with a drive:
both use the same planner action server and can preempt one another.

The test records poses, commands, recoveries and the final local costmap. It
cancels after 30 seconds without translation or 230 seconds total, and checks
sampled robot-center positions against a 0.30 m circular footprint and original shelf
mask. A successful planning-only test is not a substitute for this driving test.
The progress checker requires 0.10 m translation per 20 seconds instead of 0.50 m,
and behavior-tree service responses may take up to 1000 ms instead of 20 ms.
Neither change disables collision checking. The DWB sampler rejects candidates
with both translation below 0.08 m/s and rotation below 0.35 rad/s. This rejects
the observed 0.022 m/s straight creep at the shelf end without forcing a minimum
speed near obstacles: if no safe candidate exists, the robot must stop. RotationShim
requests zero translation while aligning to the next path direction; no fixed
90-degree command bypasses the planned path.
The previous configuration passed a (11.19, -0.78) to (11.21, 1.52) test in
174.3 seconds, but subsequently failed a right-to-left turnaround. That failure
is not treated as a passed regression. Real obstacle geometry and localization
errors still need separate on-robot testing.

With the single-inflation and heading-alignment configuration, three sequential
driving tests on 2026-10-19 succeeded: spawn to (11.21, 1.52) in 110.4 s,
right-to-left turnaround to (0.68, 2.20) in 99.9 s, then back to (11.21, 1.52)
in 87.0 s. All had zero recoveries and no sampled 0.30 m circular-clearance
violations. A subsequent stationary 15-second CPU sample measured 56.6%.

The four-wheel skid-steer model uses measured 0.343 m track / 0.315 m wheelbase.
Wheel radius 0.065 m and sensor height 0.45 m are nominal simulation dimensions,
not hardware calibration. Sensor planar offset is -0.15 m and yaw is pi.
The warehouse profile uses AMCL, Navfn, RotationShim + DWB and velocity smoothing. Forward speed
is capped at 0.24 m/s and angular speed at 0.75 rad/s. Heading errors above 0.50 rad
trigger a stationary turn at up to 0.65 rad/s, releasing the shim near
0.25 rad. The 28.6-degree entry / 14.3-degree exit thresholds deliberately allow
rough alignment instead of repeatedly correcting small heading errors; the final
goal tolerance remains 0.30 rad. The shim samples the path 0.50 m ahead to align
earlier at corners. Footprint collision prediction remains enabled.
Angular acceleration and braking are 1.2 rad/s² throughout the simulator.
Linear acceleration is 0.20 m/s²
and braking 0.30 m/s²; the local costmap uses 0.03 m cells to match the saved map.
The 2026-10-19 speed increase synchronizes the controller, smoother and simulated
drive limits at 0.24 m/s; Gazebo's braking limit is also 0.30 m/s². Before the
faster-turning change, repeated outward/return drives succeeded in
59.7/58.2 s, both with zero recoveries and no sampled shelf-clearance violations;
measured odometry reached 0.24 m/s. These static-scene tests do not validate real
hardware or dynamic-obstacle stopping distances. The original-stack comparison
below deliberately retains its separate 0.12/0.10 m/s forward/reverse bounds.

A 2026-10-19 RPP trial completed the lower-to-middle shelf detour in 130.7 s
but triggered nine recoveries near the aisle entrance. It was rejected as the
default controller; the faster-turning configuration retains DWB instead.
The faster DWB configuration completed that 23 m detour in 116.7 s with zero
recoveries. After rejecting the residual 0.022 m/s creep candidates, the reverse
middle-to-lower detour completed in 105.2 s, also with zero recoveries and no
sampled 0.30 m shelf-clearance violations. These are opposite-direction tests,
not a controlled timing comparison. Eight unit checks passed.
With the relaxed 0.50/0.25 rad heading thresholds, the middle-to-lower detour
completed in 105.7 s with zero recoveries and no sampled 0.30 m shelf-clearance
violations. This verifies passage and clearance, not elimination of every steering
correction; obstacle avoidance and DWB path tracking remain active.

Simulation is isolated on ROS_DOMAIN_ID=84, ROS_LOCALHOST_ONLY=1 and a separate
Ignition partition. No serial, camera or real robot launch files are used.
The initial localization is set automatically. `2D Pose Estimate` changes that
localization; select **Nav2 Goal** to command a destination. The view is fixed to
`map` so robot movement is visible instead of following the robot at screen center.
RViz respawns after a crash, and the dedicated VNC server retries X11 connections.
Use RViz's Nav2 Goal tool for a nearby goal in clear known space; Ctrl+C in the
launch terminal stops all simulation nodes. Additional ROS terminals must export
the same domain and localhost settings. Do not run start.sh twice simultaneously.

Dependencies include `ros-humble-ros-gz`, `ros-humble-nav2-bringup`,
`ros-humble-nav2-rotation-shim-controller`, `ros-humble-nav2-regulated-pure-pursuit-controller`,
`ros-humble-diagnostic-updater`, `ros-humble-rviz2`, `python3-pil`, `python3-yaml`,
`xvfb`, `x11vnc`, `xfwm4` and Mesa software rendering. The launcher deliberately uses standard Mesa/ROS
libraries instead of the RDK vendor EGL library used by the physical camera stack.
The Ogre compatibility renderer and Qt GLX backend avoid the board's Ogre2 EGL
device-enumeration failure. If the Gazebo server exits, the ROS launch shuts down.

## Original one-click stack comparison (experimental)

`scripts/start_nav.sh` originally uses the project's predictive laser localizer,
costmap global planner, rollout avoidance and Ackermann Pure Pursuit nodes, not
Nav2 DWB. To compare those existing nodes on the same simulator, stop the current
launch first, then run:

```bash
bash simulation/warehouse/start_original.sh
```

This requires the project's `install/` packages. It does not launch the physical
robot, camera, YOLO or mission strategy. RViz uses **2D Goal Pose**, publishing
ordinary z=0 goals; the old numbered inspection routes are not automatically run.
`start.sh` remains the default Nav2 comparison baseline.

Only runtime copies are adapted: forward/reverse limits are 0.12/0.10 m/s,
`odom_combined` is mapped to simulated `odom`, unknown PGM 205 becomes 127 for
compatibility with the original loader, and point-based costmaps are given
0.30 m wall / 0.35 m shelf body clearance. Original controller algorithms,
installed rollout settings, real maps and real navigation parameter files are unchanged.

The 2026-10-19 trial passed a short drive and one shelf-entry trip (148.7 s),
mostly in reverse. The return attempt breached the 0.30 m test clearance after
1.4 s and was canceled. This is **not** a validated replacement for the four-wheel
skid-steer navigation stack; the active simulation was restored to Nav2.
The driving test now cancels live on a clearance breach instead of only checking
the recorded path after completion. Keep the original comparison supervised.

Camera perception in `origincar_bringup/launch/real_navigation.launch.py` is now
off by default (`use_camera:=false`), with camera-package lookup deferred until
enabled. Source and drivers remain installed; `use_camera:=true` explicitly
restores the camera/YOLO launch if needed later. No hardware navigation was run
for this comparison.

## CPU usage

The launcher limits llvmpipe to two rendering workers (`LP_NUM_THREADS=2`, see
[Mesa's environment-variable documentation](https://docs.mesa3d.org/envvars.html)).
RViz refreshes at 3 FPS rather than 15 FPS; the laser retains 540 rays at 5 Hz
rather than 10 Hz. Physics uses a 0.02 s step (50 Hz) rather than 0.005 s.
The target real-time factor remains 1; the clock is not deliberately slowed down.
The requested odometry rate remains 30 Hz (actual output is quantized by physics
steps), and navigation control remains 10 Hz. Map resolution,
robot dimensions and planner are unchanged by those CPU-specific settings.
The corner tuning above separately reduces forward speed and corrects inflation.

The tradeoff is less-fluid visualization and a longer sensor/physics interval;
this setup is for low-speed indoor navigation, not high-speed dynamics validation.
The pre-optimization version is preserved in Git commit `17c955a`.
On the eight-core robot computer, 15-second samples while stationary with the
same map and RViz open measured 94.86% total CPU before and 58.71% after.
These are interval measurements, not a guaranteed ceiling during navigation.
Unit checks, continuous sensor/clock/odometry, shelf-detour planning, a short
drive and a roughly 90-degree rotation goal all passed after the change.
