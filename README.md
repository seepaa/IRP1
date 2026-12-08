# D.U.C.K. tour guide

CS 4023/5023 final project: a TurtleBot 4 (ROS 2 Jazzy) robot tour guide in
REPF B4. Drive it along a route once and mark the stops (teach); it then
leads the tour by itself, pausing at each stop (repeat). It stops for
people in the way, waits when the group falls behind, and chimes when that
happens. Safety stays with the reactive controller underneath.

Package `proj1`:

| Path | What it is |
|---|---|
| `proj1/launch/robot.launch.py` | Starts the lidar, disables bump reflexes, runs the controller and mapper on the real robot |
| `proj1/proj1/reactive_node.py` | Controller: halt, teleop, escape, avoid, nav (tour), random turn, forward |
| `proj1/proj1/occupancy_mapper.py` | Mapper: publishes `/map` (`nav_msgs/OccupancyGrid`) |
| `proj1/proj1/tour_recorder.py` | Records a tour: breadcrumbs and stops (`k` or `mark`) |
| `proj1/proj1/tour_runner.py` | Runs a tour: steering, stops, recovery, party check, chimes |
| `proj1/proj1/tour.py`, `go_to_point.py`, `tour_follower.py`, `perception.py`, `chimes.py` | Pure-Python logic, tested with pytest in `proj1/test/` |

Design decisions with reasons: `docs/design_decisions.md`. The Project 1
Gazebo simulation: `docs/simulation.md`.

# Setup on the TurtleBot 4

You need five terminals. Terminal 1 is an SSH session on the robot;
Terminals 2 to 5 run on the lab desktop (Terminal 0 builds the code once).
Replace anything in `<angle brackets>` with your own values. The robot's own
drivers already publish `/scan`, `/odom`, `/hazard_detection` and `/tf`, so no
Gazebo is involved.

| Terminal | Runs on | Purpose |
|---|---|---|
| 0 | Desktop | Download and build the code (once) |
| 1 | Robot (SSH) | Lidar driver, undock |
| 2 | Desktop | Launch the controller, mapper and RViz |
| 3 | Desktop | Keyboard control |
| 4 | Desktop | Record a tour, then run it |
| 5 | Desktop | Save the tour (and other service calls) |
| 6 | Desktop | RViz on its own, only if it was closed (optional) |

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

**Terminal 2, controller, mapper and RViz** (the only terminal that restarts
the daemon; `forward_speed:=0.0` keeps the robot still between key presses,
which recording and demos need; `rviz:=true` opens RViz with the map, robot
and tour). Start it with the robot near the start of the tour: the map is
centred on where the robot is when the launch starts.

```bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=6
export ROS_DISCOVERY_SERVER=";;;;;;10.194.16.40:11811;"
export ROS_SUPER_CLIENT=True
ros2 daemon stop; ros2 daemon start
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch proj1 robot.launch.py forward_speed:=0.0 rviz:=true
```

Wait for `Behavior: forward`. The RViz window opens on its own. It shows the
map building up, the lidar points (red), the robot and its trail (green
arrows), and the tour: the route as a blue line and the stops as orange
dots with their names. The route appears while recording (it grows as you
drive) and while a tour runs.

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

**Terminal 6, RViz on its own (only if you closed the RViz window, or
launched Terminal 2 without `rviz:=true`; it can be opened and closed any
time without touching the robot):**

```bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=6
export ROS_DISCOVERY_SERVER=";;;;;;10.194.16.40:11811;"
export ROS_SUPER_CLIENT=True
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
rviz2 -d ~/ros2_ws/install/proj1/share/proj1/rviz/tour.rviz
```


> **Watch for the handout typo.** The OU handout prints
> `export ROS_DISCOVERY_SERVER:"..."` with a colon. It must be `=`. With the
> colon, the desktop can't see the robot and nothing below works.

## Terminal 0: build (desktop, once)

If the repo is not on this machine yet:

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone -b final-project https://github.com/seepaa/IRP1
```

If it is already there from an earlier project:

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
ros2 launch proj1 robot.launch.py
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
ros2 launch proj1 robot.launch.py forward_speed:=0.08 turn_speed:=0.4
ros2 launch proj1 robot.launch.py halt_on_cliff:=false
```

All options: `forward_speed:=0.1` (m/s), `turn_speed:=0.5` (rad/s),
`mapper:=false` (skip the mapper; it is on by default), `halt_on_cliff:=false`,
`start_lidar:=false`, `disable_reflexes:=false`, `stamped:=false`,
`rviz:=true` (open RViz with the map, robot and tour).

Do **not** use the simulation's `ROS_LOCALHOST_ONLY=0` / `ROS_DOMAIN_ID=42`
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
again. A bump still stops the robot (3 s), then it backs up 1 ft. Lower the speeds with `z` and `c` to
about 0.1 m/s and 0.2 rad/s.

## Terminal 4: record a tour (desktop)

For recording and demos, launch Terminal 2 with
`ros2 launch proj1 robot.launch.py forward_speed:=0.0 rviz:=true`. The robot then stays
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
breadcrumbs, pauses 5 s at each stop, and parks at the end. To run the tour
again, put the robot back on the mark the same way and run the same command;
the tour is not re-recorded.

Do not use `/reset_pose` for tours. It resets the position but not the
heading, which rotates the tour. A heading error when placing the robot also
rotates the whole tour (10 degrees is about 0.5 m sideways at 3 m), so line
up with the heading strip each time. The controller log in Terminal 2 shows `Behavior: nav` while it
steers; a bump, escape or avoid still takes over. After a bump the robot
stops for 3 s, backs up 1 ft, and the runner steers it back onto the
breadcrumbs (`bump_wait`, `bump_backup` on the controller;
`bump_backup:=0.0` restores a plain stop). The runner logs
`Arrived at stop_1: error X cm` at each stop and appends the same numbers to
`~/tours/results.csv`. Options, for example:

```bash
ros2 run proj1 tour_runner --ros-args -p pause_duration:=10.0 -p max_speed:=0.08
```

To test the nav input by hand, without a tour (Ctrl+C to stop; the robot
goes back to wandering within 0.5 s):

```bash
ros2 topic pub -r 10 /nav_cmd geometry_msgs/msg/Twist "{linear: {x: 0.05}}"
```

### Someone in the way (blocked-path recovery)

On by default. The runner watches the robot's *lane*: a strip 0.3 m either
side of the line to the next breadcrumb, so anything the robot's body would
hit counts, not only what is dead ahead.

1. Something within 0.5 m in the lane: it logs `Path blocked (0.45 m
   ahead); waiting` and stops (people usually step aside).
2. Lane clear out to 0.65 m for 1 s: `Way clear; resuming the tour`. The
   extra 0.15 m stops it flickering between blocked and clear when
   something sits right at the limit.
3. Still blocked after 5 s (a chair will not move), or blocked again
   within 10 s of resuming: `Going around it (detour 1 this leg)`. It aims
   at the breadcrumb about 1 m further along (moved further on if something
   sits on it, never past the next stop) and drives along the open lane
   closest to that direction, keeping to the side it first picked. As soon
   as the straight line to that breadcrumb is open it rejoins the tour
   (`Way clear; resuming the tour`).
4. Boxed in, or still going around after 30 s: it stops and goes back to
   step 1, so it waits and tries again rather than wandering off.

Bumps: the controller stops for 3 s and backs up 1 ft, and the runner
remembers the spot it hit for 60 s (`Bump: steering around this spot`), so
it steers around things the lidar cannot see instead of hitting them again.

Every event is appended to `~/tours/events.csv`. Options: `half_width`
(0.3 m), `block_distance` (0.5 m), `release_margin` (0.15 m),
`detour_after` (5 s), `reblock_window` (10 s), `detour_ahead` (4
breadcrumbs), `detour_timeout` (30 s), `bump_memory` (60 s). Narrow
doorways: lower `half_width` (not below 0.2, the robot is 0.34 m wide).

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
| Tour starts | "quack quack" (follow me!) |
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
     branch. Run `cd ~/ros2_ws/src/IRP1 && git switch final-project && git pull`,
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
   ros2 param get /_do_not_use/motion_control reflexes_enabled
   ros2 param set /_do_not_use/motion_control reflexes_enabled false
```

7. **Robot stops at dark floor tape** — Ctrl+C, then
   `ros2 launch proj1 robot.launch.py halt_on_cliff:=false`
8. **Too fast or too slow** — Ctrl+C, then
   `ros2 launch proj1 robot.launch.py forward_speed:=0.08 turn_speed:=0.4`
9. **`could not disable Create 3 reflexes: Node not found`** about two
   minutes after launch: on these robots the Create 3 nodes sit under
   `/_do_not_use` behind a relay (`create3_repub`), and the launch uses
   `/_do_not_use/motion_control` (fixed Dec 8). If this still appears, list
   the node's real name with `ros2 node list | grep motion_control` and use
   it in the commands in 6. Until then the robot backs up briefly on its
   own after a bump, then the controller's bump recovery (wait 3 s, back up
   1 ft) takes over. Tours still finish.
10. **Mapper warns `Robot odom pose (...) is outside the map grid`**: the
    map is 20 m x 20 m, centred on where the robot was when the launch
    started. The robot has driven more than 10 m from there. Restart the
    launch with the robot near the tour to centre the map again; tours are
    not affected.
11. **Tour runner drives the wrong way or the tour comes out rotated**: the
    robot was not on the tape mark or not facing the same way as when
    recording. Ctrl+C, line it up, run again. A tour recorded before the
    Dec 7 update (no `relative_to_start` in the file) only works in the same
    session without moving the robot by hand; record it again.
12. **After a bump the robot backs up only a few cm** (controller logs
    `Create 3 backup limit after 0.05 m`): the Create 3 refuses to reverse
    further because it has no cliff sensors at the back. The launch lifts that
    by setting `safety_override` to `backup_only` (worked Dec 8: 0.31 m
    back-up). If it did not, see 9, or try:
    `ros2 param set /_do_not_use/motion_control safety_override backup_only`. If that
    fails too, nothing breaks: the runner still steers around the bumped
    spot, it just has less room to turn.
13. **Controller logs `No /scan for 2.3 s; stopped`**: the lidar went quiet,
    so the robot stops rather than drive blind, and carries on when scans
    come back. If it lasts, run `ros2 topic info /scan` (two publishers:
    see the Dec 7 double-driver fix) and `ros2 topic hz /scan` on the
    desktop and on the robot. Robot fine but desktop not: Wi-Fi. Robot not:
    restart the lidar motor with
    `ros2 service call /start_motor std_srvs/srv/Empty "{}"`.
