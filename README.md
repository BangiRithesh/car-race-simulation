# ROS 2 Jazzy + Gazebo Harmonic 3-Car Oval Race (`race_ws`)

A complete, self-contained 3-car racing simulation built for **ROS 2 Jazzy** and **Gazebo Harmonic** (`gz sim`). One player car (`player`) competes against two autonomous lookahead waypoint-following AI cars (`ai1`, `ai2`) on a counter-clockwise oval track with checkpoint gate detection, lap timing, safety velocity gating, and an ANSI terminal dashboard.

![Gazebo Sim running the three-car race](assets/gazebo-race-simulation.png)

---

## Architecture Diagram

```text
+-----------------------------------------------------------------------------------+
|                           Gazebo Harmonic (race_track.sdf)                        |
|                                                                                   |
|  +-------------------+   +-------------------+   +-------------------+            |
|  |  player (Red)     |   |  ai1 (Blue)       |   |  ai2 (Green)      |            |
|  | DiffDrive + Pose  |   | DiffDrive + Pose  |   | DiffDrive + Pose  |            |
|  +---------+---------+   +---------+---------+   +---------+---------+            |
|            ^                       ^                       ^                      |
+------------|-----------------------|-----------------------|----------------------+
             |                       |                       |
             |      ros_gz_bridge (parameter_bridge)         |
             |  /clock, /model/<car>/pose, /<car>/cmd_vel, /<car>/odom
             v                       v                       v
+-----------------------------------------------------------------------------------+
|                                  ROS 2 Jazzy Graph                                |
|                                                                                   |
|  /model/<car>/pose ---> [ pose_relay ] ---> /<car>/ground_truth_pose (World Frame)|
|                                               |                                   |
|                        +----------------------+----------------------+            |
|                        |                                             |            |
|                        v                                             v            |
|              [ race_manager ]                                 [ ai_driver ]       |
|         (WAITING -> COUNTDOWN -> RACING -> FINISHED)        (ai1 @ 1.1 m/s,       |
|         (CP0 -> CP1 -> CP2 -> CP3 -> CP0 Lap Timer)          ai2 @ 1.25 m/s)      |
|                        |                                             |            |
|                        +-----> /race/status (Transient Local) -------+            |
|                                     |                 |                           |
|                                     v                 v                           |
|  [KeyPublisher] ---> [teleop_car] ---> [cmd_vel_gate] ---> /player/cmd_vel        |
|                   [race_hud]        (/player/cmd_vel_raw)                        |
+-----------------------------------------------------------------------------------+
```

---

## Prerequisites & Installation (Ubuntu 24.04 / WSL2)

```bash
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro \
  ros-jazzy-teleop-twist-keyboard python3-colcon-common-extensions python3-pytest
source /opt/ros/jazzy/setup.bash
gz sim --version   # Expect Gazebo Sim, version 8.x (Harmonic)
```

---

## Build & Unit Test Instructions

```bash
cd ~/projects/race_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

# Run pure-Python unit tests (no Gazebo required)
colcon test --packages-select race_nodes --event-handlers console_direct+
colcon test-result --verbose
```

---

## Running the Full Race (3 Terminals)

### Start everything
```bash
cd ~/projects/race_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch race_sim race.launch.py
```
One launch starts Gazebo, the bridges, both AI drivers, race manager, HUD, and player teleop.
The default race ends and announces a winner when the first car completes one full lap.
Optional arguments: `gui:=false` for headless mode, `laps:=3` to require more laps, or
`auto_start_delay:=5.0`.

---

## Player Controls (`teleop_car`)

| Key | Action |
| :--- | :--- |
| `W` / `S` | Drive forward / reverse with smooth acceleration while held; stop after release |
| `A` / `D` | Steer left / right (`angular.z = ±1.5 rad/s`) while held; straighten when released |
| `Space` | Immediate brake |

For GUI play, focus the Gazebo window once and use W/A/D; input is read from Gazebo's
keyboard publisher, not from the launch terminal. Controls release after `0.75 s` without
a key-repeat event. In headless mode, the launch terminal accepts the same keys.

The world opens centered on the oval track with the stadium stands, crowd, and corner
floodlights. The spatial grid is disabled; the standard scene, context-menu, camera, and
keyboard GUI plugins remain available. In Gazebo, scroll the mouse wheel or right-drag to
zoom, and middle-drag (or Shift + left-drag) to orbit.

All cars start abreast on the same start line. Each launch independently randomizes both
AI cars' target speeds within their configured ranges. The first car to complete the
required laps is recorded as the winner, but the race and simulation continue until all
three cars finish. The launch then shuts down. Terminal logs are limited to overtakes,
the final result, and a warning if the configured race timeout is exceeded.

---

## Configuration Parameters (`race_sim/config/race.yaml`)

| Key | Default | Description |
| :--- | :--- | :--- |
| `race.total_laps` | `1` | Number of full CCW laps (`CP0 -> CP1 -> CP2 -> CP3 -> CP0`) needed for a win |
| `race.auto_start_delay` | `5.0` | Seconds in `WAITING` before automatic 3-2-1 `COUNTDOWN` (`0.0` requires `/race/start` service) |
| `race.race_timeout` | `180.0` | Seconds in `RACING` before a long-race warning; cars continue until all finish |
| `race.player_max_speed` | `2.5` | Maximum clamped linear speed (m/s) for the player car |
| `track.half_x` / `track.half_y` | `7.5` / `4.0` | Track centerline half-extents (m) |
| `cars[].min_speed` / `cars[].max_speed` | `1.4` / `3.4` for both AIs | Per-launch random AI target speed range (m/s); both cars use the same range |
| `cars[].lane_offset` | `+0.5` / `-0.5` | Positive shrinks loop toward infield (`ai1`); negative expands toward outer wall (`ai2`) |

---

## Known Issues & WSL2 Tips

1. **WSL2 OpenGL / Ogre2 Rendering**: If Gazebo's 3D window flickers or crashes on integrated GPUs inside WSL2, export `export LIBGL_ALWAYS_SOFTWARE=1` before running `ros2 launch`.
2. **Startup Timing**: Spawning cars waits `2.0 s` via `TimerAction` so Gazebo finishes loading `race_track.sdf` first.
