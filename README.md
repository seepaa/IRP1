# Robotics_Project_1

CS 4023/5023 Projects 1 and 2: a TurtleBot 4 (ROS 2 Jazzy) running a
reactive, subsumption-style controller. Project 2 runs it on a **physical**
TurtleBot 4 in REPF B4; Project 1 ran it in Gazebo Harmonic, building an
occupancy-grid map of a room and L-shaped hallway.

Package `proj1`:

| Path | What it is |
|---|---|
| `proj1/launch/robot.launch.py` | **Project 2.** Starts the lidar, disables bump reflexes, runs the controller on the real robot |
| `proj1/launch/simulation.launch.py` | Project 1. Starts Gazebo, spawns the TurtleBot 4, runs both nodes |
| `proj1/worlds/cust_robo_room.sdf` | Project 1 room and hallway (`<world name="project1_world">`) |
| `proj1/proj1/reactive_node.py` | Controller: halt, teleop, escape, avoid, random turn, forward |
| `proj1/proj1/occupancy_mapper.py` | Mapper: publishes `/map` (`nav_msgs/OccupancyGrid`) |

# Project 2: physical TurtleBot 4

You need five terminals. Terminal 1 is an SSH session on the robot;
Terminals 2 to 5 run on the lab desktop (Terminal 0 builds the code once).
Replace anything in `<angle brackets>` with your own values. The robot's own
drivers already publish `/scan`, `/odom`, `/hazard_detection` and `/tf`, so no
Gazebo is involved.

| Terminal | Runs on | Purpose |
|---|---|---|
| 0 | Desktop | Download and build the code (once) |
| 1 | Robot (SSH) | Lidar driver, undock |
| 2 | Desktop | Launch the controller and mapper |
| 3 | Desktop | Keyboard control |
| 4 | Desktop | Record a tour, then run it |
| 5 | Desktop | Save the tour (and other service calls) |

## Quick start: all five terminals (copy and paste)

These blocks are filled in for `leatherback` (robot 6, `10.194.16.40`). For
another robot, run `robot-setup.sh` and use the domain number and
`ROS_DISCOVERY_SERVER` line it prints instead (the number of `;` before the
IP equals the robot number). Paste each block into its own new terminal, in
order. The sections after this one explain every step.

**Terminal 1, robot (SSH, password `student`):**

```bash
ssh student@leatherback.cs.nor.ou.edu
```

```bash
ros2 topic info /scan
```

If it shows `Publisher count: 0`, start the lidar driver and leave it running
(if it shows 2, see Terminal 1 below):

```bash
ros2 launch turtlebot4_bringup rplidar.launch.py
```

**Terminal 2, controller and mapper** (the only terminal that restarts the
daemon; `forward_speed:=0.0` keeps the robot still between key presses, which
recording and demos need):

```bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=6
export ROS_DISCOVERY_SERVER=";;;;;;10.194.16.40:11811;"
export ROS_SUPER_CLIENT=True
ros2 daemon stop; ros2 daemon start
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch proj1 robot.launch.py forward_speed:=0.0
```

Wait for `Behavior: forward`.

**Terminal 3, keyboard:**

```bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=6
export ROS_DISCOVERY_SERVER=";;;;;;10.194.16.40:11811;"
export ROS_SUPER_CLIENT=True
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r cmd_vel:=/teleop_cmd
```

**Terminal 4, tour recorder, then tour runner.** Drive the robot onto the
tape mark with Terminal 3 and press `k` first, then:

```bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=6
export ROS_DISCOVERY_SERVER=";;;;;;10.194.16.40:11811;"
export ROS_SUPER_CLIENT=True
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run proj1 tour_recorder
```

Drive the route; press `k` at each stop (it marks the stop). After saving in
Terminal 5, press Ctrl+C here, put the robot back on the mark facing the same
way, take your hands off the keyboard, and run:

```bash
ros2 run proj1 tour_runner
```

**Terminal 5, save the tour and other service calls:**

```bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=6
export ROS_DISCOVERY_SERVER=";;;;;;10.194.16.40:11811;"
export ROS_SUPER_CLIENT=True
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
alias mark='ros2 service call /tour_recorder/mark_stop std_srvs/srv/Trigger'
alias save='ros2 service call /tour_recorder/save_tour std_srvs/srv/Trigger'
```

Type `save` when the route is done (and `mark` if `k` ever fails to mark a
stop).

> **Watch for the handout typo.** The OU handout prints
> `export ROS_DISCOVERY_SERVER:"..."` with a colon. It must be `=`. With the
> colon, the desktop can't see the robot and nothing below works.

## Terminal 0: build (desktop, once)

If the repo is not on this machine yet:

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone -b final-project https://github.com/seepaa/IRP1
```

If it is already there from Project 1 or 2:

```bash
cd ~/ros2_ws/src/IRP1
git fetch && git switch final-project && git pull
```

Only `~/ros2_ws/src/IRP1` gets built. Edits made in any other copy of the repo
(for example `~/IRP1`) do not reach the robot.

Then build:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select proj1
```

The build should end with `Finished <<< proj1`. You can close this terminal
afterwards.

## Terminal 1: robot (SSH)

Put the robot on the floor, lifting it by the base only (never by the tower or
sensors). Then log in (password: `student`) and check that the lidar driver
is publishing:

```bash
ssh student@<robotName>.cs.nor.ou.edu
ros2 topic info /scan
```

It must show exactly `Publisher count: 1`. `ros2 topic list` is not enough:
it lists `/scan` even when nothing publishes it. If the count is 0, start
the lidar driver and leave it running in this terminal. If the count is 2,
two drivers are fighting over the lidar and neither sends usable scans:
press Ctrl+C on the one in this terminal, check again, and start it again
only if the count drops to 0.


```bash
ros2 launch turtlebot4_bringup rplidar.launch.py
```

It should print `RPLidar health status : '0'` and `current scan mode: ...`.
Do not run `turtlebot4_bringup robot.launch.py` here: those nodes are already
running on the robot, so it starts duplicates and still has no lidar.

Robot names and numbers (`robot-setup.sh` prints the number):
`sulcata` 0, `snapper` 1, `loggerhead` 2, `testudo` 3, `galapagos` 4,
`terrapin` 5, `leatherback` 6, `hawksbill` 7, `matamata` 8, `softshell` 9.

If the robot is on its dock, undock it:

```bash
ros2 action send_goal /undock irobot_create_msgs/action/Undock "{}"
```

Leave this terminal open. If the lidar driver is running in it, closing it
stops `/scan`. It is also needed to stop the LiDAR at the end.

## Terminal 2: launch the project (desktop)

Run the setup script and enter the robot's name:

```bash
robot-setup.sh
```

It prints a list of commands. Run them in order, using the numbers it printed
(note the `=` after `ROS_DISCOVERY_SERVER`). The number of `;` before the IP
equals the robot number, so copy the line exactly as printed. For
`leatherback` it is `";;;;;;10.194.16.40:11811;"` (six `;`):

```bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=<number it printed>
export ROS_DISCOVERY_SERVER=";;;;;;;;<IP it printed>:11811;"
export ROS_SUPER_CLIENT=True
ros2 daemon stop
ros2 daemon start
```

Then build, load the workspace, and launch:

```bash
cd ~/ros2_ws
ls src/IRP1/proj1/package.xml                # must exist
source /opt/ros/jazzy/setup.bash
colcon build --packages-select proj1         # must end with "Finished <<< proj1"
source install/setup.bash                    # loads your workspace into this terminal
ros2 pkg prefix proj1                        # should print ~/ros2_ws/install/proj1
ros2 launch proj1 robot.launch.py mapper:=true   # mapper is required for Project 2
```

You should see, in order:

1. `Waiting for /odom and /scan...` once or twice, then the LiDAR spins.
2. `Lidar yaw offset: 90.0 deg`
3. `Create 3 reflexes disabled`
4. `Behavior: forward`, and the robot starts driving.

One `No TF base_link <- rplidar_link yet; skipping scan.` warning from the
mapper at startup is normal. If `Waiting for /odom and /scan...` repeats for
more than 20 s, see "If something goes wrong", item 3.

Optional settings go on the end of the launch line. Press Ctrl+C to stop
first, then relaunch with them, for example:

```bash
ros2 launch proj1 robot.launch.py mapper:=true forward_speed:=0.08 turn_speed:=0.4
ros2 launch proj1 robot.launch.py mapper:=true halt_on_cliff:=false
```

All options: `forward_speed:=0.1` (m/s), `turn_speed:=0.5` (rad/s),
`mapper:=false` (skip the mapper; it is on by default and required for Project 2), `halt_on_cliff:=false`,
`start_lidar:=false`, `disable_reflexes:=false`, `stamped:=false`.

Do **not** use the Project 1 `ROS_LOCALHOST_ONLY=0` / `ROS_DOMAIN_ID=42`
exports here: they put the terminal on a different network than the robot.

## Terminal 3: keyboard control (desktop)

Open a new terminal. Run the same exports as Terminal 2 (same numbers), then
load ROS and the project. Every new terminal needs all of these lines,
including `unset ROS_LOCALHOST_ONLY`:

```bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=<number it printed>
export ROS_DISCOVERY_SERVER=";;;;;;;;<IP it printed>:11811;"
export ROS_SUPER_CLIENT=True
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
```

Leave out `ros2 daemon stop; ros2 daemon start` here. Restarting the daemon
while the launch is running crashes the launch's reflex-disable step (Ubuntu
shows a "ros2 stopped" crash window).

Start the keyboard controller:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r cmd_vel:=/teleop_cmd
```

Click into this terminal before pressing keys: `i` forward, `j`/`l` turn, `k`
stop. Each key press takes control for 5 s, then the robot drives itself
again. A bump still halts the robot. Lower the speeds with `z` and `c` to
about 0.1 m/s and 0.2 rad/s.

## Terminal 4: record a tour (desktop)

For recording and demos, launch Terminal 2 with
`ros2 launch proj1 robot.launch.py forward_speed:=0.0`. The robot then stays
still between key presses instead of wandering off. The tour runner sends its
own speeds, so this setting does not slow the tour.

Put a tape mark on the floor, plus a strip along one side of the robot to
mark its heading. Drive the robot onto the mark, facing the start direction,
and press `k`. Then open a new terminal with the same lines as Terminal 3
(exports and `source`, no daemon restart) and start the recorder:

```bash
ros2 run proj1 tour_recorder
```

It prints `Start pose set; tour is relative to it`. Everything is stored
relative to this pose (metres ahead and to the left), so the robot must be
on the mark when the recorder starts.

Open Terminal 5 the same way and paste these shortcuts once:

```bash
alias mark='ros2 service call /tour_recorder/mark_stop std_srvs/srv/Trigger'
alias save='ros2 service call /tour_recorder/save_tour std_srvs/srv/Trigger'
```

Drive the route with the keyboard in Terminal 3. At each stop, press `k`:
while the recorder runs, `k` stops the robot **and** marks a stop, and the
recorder prints `Marked stop_N at (...)`. A `k` within 0.25 m of the last
stop (or the start) is ignored, so pressing it twice does not make two
stops. At the end, type `save` in Terminal 5. The reply should be
`Saved N stops and M breadcrumbs to /home/<user>/tours/tour.json`.

If `k` does not print `Marked`, type `mark` in Terminal 5 instead; it always
works. To record without `k` marking stops, start the recorder with
`ros2 run proj1 tour_recorder --ros-args -p mark_on_stop_key:=false` and
use `mark`.

## Terminal 4: run a tour (desktop)

Stop the recorder (Ctrl+C). Put the robot back on the tape mark, facing the
same way as when recording (carrying it is fine). Do not touch the keyboard
from here on: any key press takes over for 5 s. Then, in Terminal 4:

```bash
ros2 run proj1 tour_runner
```

The runner prints `Tour started (relative to this start pose)`, follows the
breadcrumbs, pauses 10 s at each stop, and parks at the end. To run the tour
again, put the robot back on the mark the same way and run the same command;
the tour is not re-recorded.

Do not use `/reset_pose` for tours. It resets the position but not the
heading, which rotates the tour. A heading error when placing the robot also
rotates the whole tour (10 degrees is about 0.5 m sideways at 3 m), so line
up with the heading strip each time. The controller log in Terminal 2 shows `Behavior: nav` while it
steers; a bump, escape or avoid still takes over. The runner logs
`Arrived at stop_1: error X cm` at each stop and appends the same numbers to
`~/tours/results.csv`. Options, for example:

```bash
ros2 run proj1 tour_runner --ros-args -p pause_duration:=5.0 -p max_speed:=0.08
```

To test the nav input by hand, without a tour (Ctrl+C to stop; the robot
goes back to wandering within 0.5 s):

```bash
ros2 topic pub -r 10 /nav_cmd geometry_msgs/msg/Twist "{linear: {x: 0.05}}"
```

### Someone in the way (blocked-path recovery)

On by default. If something is within 0.5 m straight ahead during a tour,
the runner logs `Path blocked (0.45 m ahead); waiting` and the robot stops.
When the way has been clear for 1 s it logs `Way clear; resuming the tour`.
If it is still blocked after 10 s it logs `Still blocked after 10 s; detour
1 of 2` and drives around on the side with more room, then rejoins the
path. After 2 detours on one leg it just waits. Every event is appended to
`~/tours/events.csv`.

To see what the lidar sectors read (for example, whether the tower posts
show up behind the robot with nobody there):

```bash
ros2 run proj1 tour_runner --ros-args -p log_sectors:=true
```

If one sector always reads a small distance with nothing there, ignore
those angles, for example `-p blanked_angles_deg:="[170.0, 175.0]"`
(degrees in the robot frame, 0 = ahead, positive = left, in start/end
pairs). To turn recovery off for a run:
`-p recover_blocked:=false`.

### Waiting for the group (party check)

On by default. Once the robot is 1.5 m into the tour, it looks for someone
on the path it just drove, within 1.5 m behind it. Only lidar returns
within 0.4 m of that path count, so tables, chairs and other robots beside
the path are ignored. If nobody is there for 3 s while driving between
stops, it logs `Nobody following for 3 s; waiting for the group` and stops.
Once someone has been back on the path for 1 s it logs `Group caught up;
continuing`. After 20 s with nobody it logs `Nobody came back after 20 s;
continuing without waiting until the next stop`. The pause at a stop never
counts. With `log_sectors:=true` it also logs `Group behind on path (m)`
(`inf` means nobody).

Options: `party_distance` (1.5 m), `party_corridor` (0.4 m),
`party_absent_after` (3 s), `party_resume_after` (1 s),
`party_give_up_after` (20 s). To turn it off: `-p party_check:=false`.

### Chimes

The tour runner plays short tunes on the Create 3 speaker (`/cmd_audio`):

| When | Sound |
|---|---|
| Path blocked | "uh oh" (two falling notes) |
| Someone lagged behind, robot waits | "uh oh", then "quack quack" |
| Group caught up, tour continues | quick happy rise |
| Nobody came back after 20 s | "uh oh" |
| Tour done | short finishing jingle |

The tunes are plain data in `proj1/proj1/chimes.py` (pitch in Hz and length
in seconds per note); edit them there and rebuild. To play one by hand, for
example the quack:

```bash
ros2 topic pub --once /cmd_audio irobot_create_msgs/msg/AudioNoteVector "{append: false, notes: [{frequency: 494, max_runtime: {nanosec: 60000000}}, {frequency: 370, max_runtime: {nanosec: 140000000}}, {frequency: 494, max_runtime: {nanosec: 60000000}}, {frequency: 370, max_runtime: {nanosec: 140000000}}]}"
```

The speaker only takes a pitch and a length for each note, with its own fixed
tone (no waveform or filter). To turn the chimes off: `-p chimes:=false`.

## Stopping after the demo

1. Press Ctrl+C in Terminal 2. It prints `Stopping lidar motor...`.
2. If the LiDAR is still spinning, stop it from Terminal 1:

```bash
   ros2 service call /stop_motor std_srvs/srv/Empty "{}"
```

3. Carry the robot back to its charging dock. The LiDAR must be stopped first.

## If something goes wrong

1. **`Package 'proj1' not found`** — that terminal hasn't loaded your
   workspace. Run:

```bash
   cd ~/ros2_ws
   source install/setup.bash
```

   If it still fails:
   - *colcon says "Duplicate package names" or builds nothing:* the repo is
     cloned more than once or in the wrong place. Find every copy with
     `find ~ -name package.xml -path "*proj1*" 2>/dev/null`, keep exactly one
     at `~/ros2_ws/src/IRP1/proj1/package.xml`, then run
     `rm -rf build install log` in `~/ros2_ws` and rebuild.
   - *Build works but `robot.launch.py` isn't found:* the clone is on the old
     branch. Run `cd ~/ros2_ws/src/IRP1 && git checkout project-2 && git pull`,
     then rebuild and re-source.
2. **Desktop `ros2 topic list` shows only `/rosout` and `/parameter_events`**
   — that terminal is missing the exports, or has `:` instead of `=`. Redo the
   `robot-setup.sh` exports and the daemon restart, then `ros2 topic list`.
3. **Stuck on `Waiting for /odom and /scan...`** — check
   `ros2 topic hz /scan` on the desktop. No data means the LiDAR isn't
   spinning; start it from Terminal 1:
   `ros2 service call /start_motor std_srvs/srv/Empty "{}"`

   If the LiDAR spins but `ros2 topic info /scan` shows `Publisher count: 0`,
   the robot's lidar driver is not running. Start it in Terminal 1 and leave
   it running (`turtlebot4-daemon-restart` does not fix this, and `student`
   cannot use `sudo`):

```bash
   ros2 launch turtlebot4_bringup rplidar.launch.py
```

   Then press Ctrl+C in Terminal 2 and launch again.
4. **`No TF base_link <- rplidar_link yet` keeps repeating** — check the
   robot's transforms with `ros2 topic echo /tf_static --once`.
5. **Logs `Behavior: forward` but the robot doesn't move** — Ctrl+C, then
   `ros2 launch proj1 robot.launch.py stamped:=false`
6. **Robot backs away by itself after a bump** — reflexes are still on:

```bash
   ros2 param get /motion_control reflexes_enabled
   ros2 param set /motion_control reflexes_enabled false
```

7. **Robot stops at dark floor tape** — Ctrl+C, then
   `ros2 launch proj1 robot.launch.py halt_on_cliff:=false`
8. **Too fast or too slow** — Ctrl+C, then
   `ros2 launch proj1 robot.launch.py forward_speed:=0.08 turn_speed:=0.4`
9. **`could not disable Create 3 reflexes: Node not found`** about two
   minutes after launch: on these robots the Create 3 sits behind a relay
   (`create3_repub`), so its `motion_control` node is not visible from the
   desktop and the reflexes stay on. Effect: after a bump the robot backs up
   briefly on its own, then the controller's `halt` takes over. Tours still
   finish. Known issue, not fixed.
10. **Mapper warns `Robot odom pose (...) is outside the map grid`**: the
    map is 20 m x 20 m around the odom origin, and odometry is not reset
    between sessions, so the robot can be more than 10 m from that origin.
    The map stops updating; tours are not affected.
11. **Tour runner drives the wrong way or the tour comes out rotated**: the
    robot was not on the tape mark or not facing the same way as when
    recording. Ctrl+C, line it up, run again. A tour recorded before the
    Dec 7 update (no `relative_to_start` in the file) only works in the same
    session without moving the robot by hand; record it again.

# Project 1: simulation

## Requirements

ROS 2 Jazzy with `turtlebot4_simulator` (for `turtlebot4_gz_bringup`),
`teleop_twist_keyboard` and `nav2_map_server`. Check with:

```bash
ros2 pkg list | grep -E 'turtlebot4_gz_bringup|irobot_create_gz|teleop_twist_keyboard|nav2_map_server'
```

## Terminal setup (every terminal)

Run these in **every** terminal before any `ros2` command:

```bash
export ROS_LOCALHOST_ONLY=0
export ROS_DOMAIN_ID=42
source /opt/ros/jazzy/setup.bash
```

Why: the lab machines set `ROS_LOCALHOST_ONLY=1` in `/etc/bash.bashrc`. With
it, ROS only discovers nodes reliably while there are few of them. The
TurtleBot 4 sim starts about 45 nodes, so nodes started after those (the
mapper, RViz) can't find each other: the map never reaches RViz, and whether
it works changes from launch to launch. `ROS_DOMAIN_ID` keeps your sim
separate from anyone else running ROS on the network. Any number from 1 to
100 works, as long as every terminal uses the same one.

To skip typing the two `export` lines each time, add them to the end of your
own `~/.bashrc`. If one terminal can't see the sim's topics, it's missing
them.

## Running

Build and launch (terminal 1):

```bash
cd ~/ros2_ws
colcon build --packages-select proj1
source install/setup.bash
ros2 launch proj1 simulation.launch.py
# optional: x:= y:= yaw:=  (start pose), world:=/path/to/other.sdf
# (its <world name> is read from the file automatically)
```

Keyboard control (terminal 2). Keys go to `/teleop_cmd`, not `/cmd_vel`,
so the controller stays in charge and a bump still halts the robot:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r cmd_vel:=/teleop_cmd
```

Click into this terminal before pressing keys. Each key press holds control
for `teleop_timeout` (5 s of sim time, longer in real time when Gazebo runs
slow), then the robot goes back to driving itself. Run only one teleop at a
time.

If the robot ignores the keyboard, check that key presses are reaching the
controller (terminal 3):

```bash
ros2 topic echo /teleop_cmd geometry_msgs/msg/TwistStamped
```

Give the type explicitly; without it, `echo` fails with "Could not determine
the type" if the teleop node is not up yet. Press a key in the teleop
terminal. A message should appear here and the controller should log
`Behavior: teleop`. If nothing appears, the problem is on the keyboard side
(wrong terminal focused, missing remap, missing `export` lines, or teleop not
running), not in the controller.

## Viewing the map

Open RViz (terminal 4):

```bash
rviz2
```

Then, in RViz:

1. In the **Displays** panel, set **Global Options → Fixed Frame** to `odom`.
2. Click **Add → By topic → /map → Map → OK**.
3. If the map doesn't appear, expand the **Map** display and set
   **Topic → Durability Policy** to `Transient Local`.
4. Optional: **Add → By topic** again for **/scan → LaserScan** (lidar) and
   **/robot_description → RobotModel** (the robot).

Gray is unknown, white is free and black is a wall. Let the robot wander, or
drive it with teleop, until the room and hallway are filled in.

If `/map` isn't in the **By topic** list, that terminal is missing the
`export` lines from [Terminal setup](#terminal-setup-every-terminal).

Save the map (writes `project1_map.pgm` and `project1_map.yaml`):

```bash
ros2 run nav2_map_server map_saver_cli -f project1_map
```

If the launch output shows "Robot odom pose ... is outside the map grid",
odometry has drifted (usually from wheels slipping against a wall) and scans
are being dropped. Steer the robot free or relaunch.

## Stopping

Ctrl+C the launch, then make sure no Gazebo server is left running. A
leftover server slows the next sim down badly and the map stops updating:

```bash
pkill -f "gz sim"
pgrep -af "gz sim"    # should print nothing
```

## Troubleshooting

If `ros2 topic info /cmd_vel` shows `geometry_msgs/msg/Twist`, relaunch with
`stamped:=false`, drop `-p stamped:=true` from the teleop command, and echo
`/teleop_cmd` as `geometry_msgs/msg/Twist`.
