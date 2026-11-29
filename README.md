# SKY-SCAN — Autonomous Indoor Exploration Drone

A simulated quadcopter that takes off, explores a two-room indoor building through a
list of waypoints, steers around obstacles with a 360° lidar, flies home and lands on
its pad. One launch command runs everything in **Gazebo Harmonic + RViz2**.

**Demo video:** [`media/SKY-SCAN_demo.mp4`](media/SKY-SCAN_demo.mp4) shows the full mission at
real speed (2:13): a building overview on the left and the drone's POV camera on the right.
Result: 7/7 waypoints reached, landed on the pad, no collisions.

| Item | Version |
|------|---------|
| OS | Ubuntu 24.04 (tested in WSL2 on Windows 11) |
| ROS 2 | Jazzy |
| Simulator | Gazebo Harmonic (gz-sim 8) |
| Language | Python 3 (`rclpy`), URDF/Xacro, SDF |

## What it does

```
spawn on pad -> arm -> TAKEOFF (1.2 m) -> WP1 ... WP7 (avoid obstacles) -> RETURN_HOME -> LAND -> disarm
```

* **Real flight physics.** The drone is not teleported. Four `MulticopterMotorModel`
  rotors make the thrust, and Gazebo's `MulticopterVelocityControl` (a Lee geometric controller)
  turns a velocity setpoint into motor speeds. ROS only sends `cmd_vel`.
* **Sensors:** 360° GPU lidar (`/scan`, 10 Hz, 10 m), IMU (`/imu`, 100 Hz), odometry
  (`/sky_scan/odom`, ground truth from the simulator), and a forward **POV camera**
  (`/sky_scan/camera`, 480×270, 10 Hz, tilted 10° down). The POV shows in a floating panel in
  Gazebo and in the *Drone POV* panel in RViz2. Gazebo only renders it while something is
  watching, so headless runs don't pay for it.
* **Obstacle avoidance ("best free heading"):** the node tests 72 headings. For each one it
  measures how far a corridor as wide as the drone plus 0.30 m margin is free. It then picks the
  free heading closest to the waypoint. Speed drops as free space shrinks, and a repulsion
  term pushes away from anything closer than 0.75 m. If the drone stops getting closer to its target
  for 10 s, it switches to *escape mode* for 4 s and favours open space over the goal direction.
  If every heading is blocked, it backs away. A waypoint that times out after 90 s is skipped
  and logged.
* **Turning:** the drone yaws its nose toward the direction it travels and slows while the nose
  is still turning, so it flies forward like a real camera drone.
* **World:** an 18 m × 10 m building. Room A and Room B are joined by a 2 m doorway, and a half
  wall divides Room B. A shelf, a pillar, a cabinet, a crate, a box and two more pillars stand
  in the rooms. Each leg of the tour has an obstacle on or next to the straight line, so you
  can watch the drone avoid it.

## Package layout

```
sky_scan_ws/
├── README.md
├── demo.sh                         live demo (cleans up old runs first)
├── record.sh / record.ps1          one-click demo video recorder
└── src/sky_scan/
    ├── urdf/sky_scan.urdf.xacro    quadcopter: body, 4 rotors, lidar, IMU + Gazebo plugins
    ├── worlds/indoor.sdf           indoor building with rooms, walls and obstacles
    ├── config/mission.yaml         waypoints, altitude, speed, safety margin
    ├── config/bridge.yaml          ROS <-> Gazebo topic bridge
    ├── config/gui.config           Gazebo window layout + overview camera
    ├── launch/sky_scan.launch.py   the single launch file
    ├── rviz/sky_scan.rviz          RViz2 layout
    ├── sky_scan/mission_node.py    state machine + telemetry + RViz markers
    ├── sky_scan/nav_math.py        avoidance math (pure Python, unit tested)
    ├── test/test_nav_math.py       15 unit tests
    └── scripts/e2e_test.sh         headless full-mission test with pass/fail checks
```

## 1. Install (once)

```bash
# ROS 2 Jazzy desktop must already be installed (https://docs.ros.org/en/jazzy/Installation.html)
sudo apt update
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher \
                    ros-jazzy-rviz2 python3-pytest python3-colcon-common-extensions
```

`ros-jazzy-ros-gz` installs Gazebo Harmonic itself, so you do not need a separate Gazebo install.

## 2. Build

```bash
cd ~/sky_scan_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 3. Launch the demo (single command)

```bash
bash ~/sky_scan_ws/demo.sh            # recommended: cleans up old runs first
# or directly:
source /opt/ros/jazzy/setup.bash && source ~/sky_scan_ws/install/setup.bash
ros2 launch sky_scan sky_scan.launch.py
```

From Windows PowerShell: `wsl -d Ubuntu-24.04 -- bash /home/nagesh/sky_scan_ws/demo.sh`

The Gazebo window and RViz2 open, the drone spawns on the yellow pad, and the mission starts
about 4 s later. No key press is needed.

Launch options:

| Argument | Default | Meaning |
|----------|---------|---------|
| `headless:=true` | `false` | Gazebo server only, no Gazebo window |
| `rviz:=false` | `true` | do not open RViz2 |
| `mission:=false` | `true` | spawn the drone but do not fly |

### What to watch

* **Gazebo:** the drone lifts off, turns toward each waypoint, curves around the orange shelf,
  passes through the blue doorway, weaves between the crate, the half wall and the blue box,
  comes back through the door, passes the pillar and lands on the pad. To follow it, right-click
  `sky_scan` in the Entity Tree and choose *Follow*. The **Drone POV camera** panel at the
  top right shows what the drone sees.
* **RViz2:** the drone model, the live lidar scan (red), the lidar map built up over time (grey),
  the flight path (blue), waypoint spheres (red = pending, yellow = active, green = reached)
  and an arrow showing the chosen heading.
* **Terminal:** one telemetry line per second:
  `state=NAVIGATE pos=(x,y,z) yaw=.. nearest_obstacle=..m target=WP3(..) dist=..m`.
  When the drone lands, the terminal prints a `MISSION_COMPLETE` summary.

### Useful topics

```bash
export ROS_DOMAIN_ID=88 GZ_PARTITION=sky_scan   # SKY-SCAN's private channels
ros2 topic echo /sky_scan/status        # telemetry line
ros2 topic echo /sky_scan/odom          # position / velocity
ros2 topic echo /scan --once            # lidar
ros2 topic echo /imu --once             # IMU
```

## 4. Record a demo video (one click)

From Windows, double-click **SKY-SCAN Record** on the Desktop, or run:

```powershell
powershell -ExecutionPolicy Bypass -File \\wsl.localhost\Ubuntu-24.04\home\nagesh\sky_scan_ws\record.ps1
```

The script flies the full mission headless, with nothing popping up while it renders. It renders
two cameras off-screen: a fixed overview of the building (1280×720) and the drone POV. Then
Windows `ffmpeg` builds **`SKY-SCAN_demo.mp4`** on the Desktop at 1920×720, 20 fps, playing at
true real-time speed. The overview is on the left; on the right are the POV, the project info
and a sim-time clock. Rendering takes about 6–8 minutes for the ~2-minute mission.

* Quick check (stops after 45 s, writes `SKY-SCAN_test.mp4`): add `-TestSeconds 45`.
* Re-encode the last frames without flying again: add `-EncodeOnly`.
* Linux only: `bash ~/sky_scan_ws/record.sh` saves the frames to `~/sky_scan_rec/seq/`.
  Encode them with any ffmpeg.
* Needs ffmpeg on Windows: `winget install Gyan.FFmpeg`.

The other Desktop shortcut, **SKY-SCAN Demo**, opens the live demo (Gazebo + POV + RViz2).

## 5. Tests

```bash
cd ~/sky_scan_ws/src/sky_scan && python3 -m pytest -q test        # 15 unit tests
cd ~/sky_scan_ws && bash src/sky_scan/scripts/e2e_test.sh           # full headless mission
```

The end-to-end test passes only if all four checks hold:

* every waypoint is reached and none is skipped;
* the drone lands within 0.6 m of the pad;
* the closest lidar return in flight stays above 0.40 m, so the drone never hit anything;
* the mission completes before the timeout.

Each run's log is saved in `~/sky_scan_ws/test_logs/`. Reference result (2026-11-29, WSL2):
`waypoints_reached=7/7 skipped=[] escapes=0 min_clearance=0.66m pad_offset=0.00m flight_time=109.7s`.
At the end, the log shows `[gazebo-1]: process has died ... exit code -15`. That line is just the
test script stopping Gazebo, not a crash.

## Change the mission

Edit `src/sky_scan/config/mission.yaml`. Waypoints are flat `x, y` pairs in metres, and you can
also change `cruise_altitude`, `cruise_speed` and `safety_margin`. With `--symlink-install` you
only need to relaunch, with no rebuild.

## Troubleshooting

* **Speed:** measured on an RTX 2050 laptop under WSL2, the sim runs at about 1.0× real time
  headless and about 0.6× with Gazebo, the POV camera and RViz2 all open.
* **Other simulations on the same machine:** SKY-SCAN runs on its own channels
  (`GZ_PARTITION=sky_scan`, `ROS_DOMAIN_ID=88`, set inside the launch file), so its `/clock`,
  `/scan` and other topics never mix with another project's. To inspect its topics from a
  terminal, first run `export ROS_DOMAIN_ID=88 GZ_PARTITION=sky_scan`.
* **Stale processes / "jump back in time" warnings:** a leftover SKY-SCAN Gazebo server is still
  running. Run `bash ~/sky_scan_ws/src/sky_scan/scripts/stop_sky_scan.sh`. It stops only SKY-SCAN
  processes, matched by `GZ_PARTITION=sky_scan`. `demo.sh` runs it automatically before and after
  each run.

* **The Gazebo window is black or crashes on WSL or a VM:** run `export LIBGL_ALWAYS_SOFTWARE=1`
  before launching, or run `headless:=true` and watch RViz2 only.
* **The drone does not take off:** check that `/sky_scan/enable` is bridged with
  `ros2 topic info /sky_scan/enable`. The mission arms the drone automatically.
* **Stale processes from an earlier run:** `pkill -f "[g]z sim"; pkill -f "[r]os_gz_bridge"`.
