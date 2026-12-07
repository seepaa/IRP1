# Design decisions: D.U.C.K. tour guide

A record of each design choice, the options considered, and why one was
picked. Use it for the poster (mainly Approach details, Discussion, and
Future work) and as talking points at the poster session. Each entry ends
with where it fits on the poster and a one-line talking point.

Last updated Dec 6, 2026.

## Architecture

### 1. Only the reactive controller drives the wheels

- **Options:** each new node (tour runner, recovery) publishes `/cmd_vel`
  itself; or all motion goes through the controller.
- **Choice:** new motion enters the controller as an input topic
  (`/nav_cmd`) with its own priority: below halt, teleop, escape and avoid;
  above random turn and forward.
- **Why:** with one owner of `/cmd_vel`, the bump halt and obstacle
  avoidance always win. Two nodes publishing the same topic fight each other
  (this is exactly what broke teleop in Project 2).
- **Poster:** Approach details (architecture figure, behavior stack).
- **Talking point:** "The tour runner only suggests motion. The controller
  decides, so safety behaviors always have the last word."

### 2. `/nav_cmd` timeout of 0.5 s

- **Options:** 0.5 s, or 5 s like teleop.
- **Choice:** 0.5 s, as a ROS parameter. Does not affect the keyboard.
- **Why:** if the tour runner crashes or stalls, the robot stops following
  its last command almost at once and falls back to the controller's own
  behaviors. Teleop needs 5 s because a person presses a key once and
  expects it to hold; the tour runner sends commands 10 times a second.
- **Poster:** Approach details (cognizant failure).
- **Talking point:** "A stale command is treated as no command, so a crashed
  planner cannot keep steering the robot."

### 3. Write go-to-point and tour following here, not with Nav2 or AMCL

- **Choice:** the steering, tour following, and (stretch) A* planner are
  written in this repo.
- **Why:** the software rubric gives 150 points for original contributions
  and lowers the score when performance comes from existing software. It is
  also small enough to explain and test completely.
- **Poster:** Approach (built here vs. used legend), Future work.
- **Talking point:** "Every part of the tour logic is original code with
  unit tests; ROS 2 and the TurtleBot drivers are the only borrowed parts."

### 4. Pure logic in plain Python, ROS nodes as thin wrappers

- **Choice:** `tour.py`, `go_to_point.py` and `tour_follower.py` have no ROS
  imports and are covered by pytest tests (18 tests). The nodes only move
  data between ROS and these functions.
- **Why:** the logic can be tested in seconds on any laptop, without a robot
  or a simulator; the code-quality rubric rewards separation of concerns.
- **Poster:** Approach details (software quality), Appendices.
- **Talking point:** "The tour logic was tested on a Mac with no ROS
  installed, before it ever ran on the robot."

### 5. Mapper on by default

- **Choice:** `robot.launch.py` starts the occupancy mapper unless
  `mapper:=false` is given.
- **Why:** the project requires `/map`, and a default that depends on
  remembering a launch flag is easy to get wrong in a demo.
- **Poster:** Approach (mapping).

## Teach: recording a tour

### 6. Record in the `odom` frame

- **Options:** `odom`, or `map` with a localization package.
- **Choice:** `odom` (TF `odom -> base_link`), matching the mapper.
- **Why:** works with no extra nodes. Trade-off: odometry drifts and resets
  to (0, 0) on reboot, so a tour must be replayed in the same session from
  the same start, for example the dock.
- **Poster:** Approach details; Discussion (drift); Future work
  (localization).
- **Talking point:** "Odometry was enough for short tours; drift is the main
  reason localization is the top future-work item."
- **Update Dec 7:** see decision 20; tours are now stored relative to the
  start pose, so the same-session limit no longer applies.

### 7. Breadcrumb every 0.25 m

- **Choice:** drop a breadcrumb each time the robot has moved 0.25 m
  (ROS parameter).
- **Why:** dense enough to follow corners, sparse enough to keep the file
  small. Measured on the robot Dec 5: mean spacing 0.255 m over 53
  breadcrumbs.
- **Poster:** Approach details; Results (recorder check).

### 8. Mark stops with a service call; each stop stores its breadcrumb index

- **Options:** service call, named stops with a custom service, or a
  keyboard key.
- **Choice:** `std_srvs/Trigger` services `/tour_recorder/mark_stop` and
  `/tour_recorder/save_tour`. Marking a stop also drops a breadcrumb there,
  and the stop remembers that breadcrumb's index.
- **Why:** no custom message package needed, and the reply says whether it
  worked. The index tells the follower exactly where along the path to
  pause, and the extra breadcrumb makes the path pass exactly through the
  stop.
- **Poster:** Approach details (tour file format); Appendices (JSON).
- **Talking point:** "A stop is just a breadcrumb with a name, so following
  the path and visiting stops are the same task."

### 9. Tour saved as JSON at `~/tours/tour.json`

- **Choice:** path is a ROS parameter, so several tours can be kept.
- **Why:** human-readable, easy to plot for the poster, easy to load in
  tests.
- **Result:** recorder check Dec 5: `stop_1` saved at (-6.215, 2.206);
  `tf2_echo` showed (-6.216, 2.206) at the same moment.

## Tour: following a tour

### 10. Blend steering (turn and drive together)

- **Options:** blend, or turn in place then drive.
- **Choice:** turn rate proportional to heading error, capped at 0.5 rad/s;
  forward speed falls linearly from full speed when facing the target to
  zero at 60 degrees of heading error.
- **Why:** smooth paths through breadcrumbs only 0.25 m apart; turning in
  place at every breadcrumb would be slow and jerky. A target behind the
  robot still makes it turn in place first.
- **Poster:** Approach details (a small diagram of heading error helps).
- **Talking point:** "The robot slows down the more it has to turn, so it
  never drives off sideways."

### 11. Reach tolerance: 0.15 m for breadcrumbs, 0.10 m for stops

- **Options:** both 0.10 m, both 0.20 m, or split.
- **Choice:** split, both ROS parameters.
- **Why:** loose on breadcrumbs so the robot flows past them, tighter at
  stops because that is where accuracy is measured and where the group
  gathers.
- **Poster:** Approach details; Results (stop accuracy is bounded by the
  0.10 m tolerance plus odometry drift).

### 12. Position only at stops, no turn to the recorded heading

- **Choice:** reach the stop's position; do not rotate to the yaw recorded
  there.
- **Why:** the must-have only requires reaching and pausing. The yaw is
  still saved, so turning to face the exhibit is an easy addition.
- **Poster:** Future work.

### 13. Fixed pause at each stop

- **Options:** fixed time, wait for a `~/continue` service call, or both.
- **Choice:** pause for `pause_duration` seconds (ROS parameter, default
  10 s), then continue.
- **Why:** hands-free during the demo; nobody has to type a command at each
  stop.
- **Poster:** Approach details; Future work (resume when the group is ready,
  using the party check).

### 14. Skip ahead when pushed off the path, never past a stop

- **Options:** strict order, or skip ahead.
- **Choice:** if a later breadcrumb is closer than the current target, jump
  to it, looking at most `skip_window` breadcrumbs ahead (default 4, about
  1 m) and never past the next stop.
- **Why:** when avoid or escape pushes the robot off course, strict order
  could make it turn back for a breadcrumb it already passed. Stopping the
  search at the next stop means stops are never skipped. The window stops a
  tour that loops back near itself from cutting across the loop.
- **Poster:** Approach details; Discussion (interaction between reactive
  avoidance and the planned path).
- **Talking point:** "When obstacle avoidance pushes the robot off the path,
  it rejoins further along instead of backing up."

### 15. Follow to the last breadcrumb

- **Options:** end at the last stop, or follow the whole recording.
- **Choice:** follow every breadcrumb.
- **Why:** a tour taught as a loop brings the robot back to its start or
  dock.
- **Poster:** Approach details.

### 16. Tour follower as a small state machine

- **Choice:** three states, FOLLOWING, PAUSED and DONE. Each step takes the
  pose and the time and returns a command plus an event (`ARRIVED_AT_STOP`,
  `TOUR_DONE`), which the node turns into chimes.
- **Why:** each state has clear rules, which makes it easy to test and to
  explain. Time is passed in rather than read from a clock, so tests can
  check "still paused at 9.9 s, moving at 10 s". Matches the sequencing
  layer of the 3T architecture.
- **Poster:** Approach details (state diagram figure).
- **Talking point:** "The sequencing layer is a three-state machine that
  never touches the wheels directly."

### 17. `/nav_cmd` is plain `Twist`; the runner keeps publishing while paused

- **Choice:** `/nav_cmd` uses `geometry_msgs/Twist`, not `TwistStamped`.
  During a pause and after the tour ends, the runner sends zero commands.
- **Why:** it is an internal topic between project nodes, so it does not
  have to follow the robot's stamped `/cmd_vel` type. Sending zeros keeps
  the nav behavior in control, so the robot holds still at a stop and parks
  at the end instead of wandering.
- **Side effect:** avoid still outranks nav, so a person stepping within
  1 ft of a paused robot makes it turn away. Safe, but it moves the robot
  off the stop.
- **Poster:** Approach details; Discussion (safety vs. holding position).

### 18. Tour runner logs its own stop accuracy

- **Choice:** at each stop, the runner logs the distance from the robot to
  the recorded stop and appends it to `~/tours/results.csv`.
- **Why:** collects the report's stop-accuracy data automatically during
  every run, with no hand measurement.
- **Caveat:** this is error in odometry coordinates. It shows how well the
  robot follows its own odometry, not drift; a tape measure check on the
  floor at a few stops shows the real-world error.
- **Poster:** Results.
- **Talking point:** "Every run writes its own accuracy log, so the results
  come straight from the robot."

### 19. If TF is missing, the runner stops steering

- **Choice:** with no pose, the runner publishes nothing; after 0.5 s the
  controller ignores `/nav_cmd` and uses its own behaviors.
- **Why:** cognizant failure: steering blind is worse than handing control
  back.
- **Poster:** Approach details (3T skills report failure).

### 20. Tours stored relative to the start pose (Dec 7)

- **Problem found on the robot:** replayed tours drove the wrong way or came
  out rotated. Carrying the robot back to the start does not move odometry,
  and the Create 3 `/reset_pose` service resets position but not heading.
- **Options:** reset odometry before every run; or store the tour relative
  to the robot's pose when recording starts and follow it relative to the
  pose when the runner starts.
- **Choice:** relative to the start pose (`relative_to_start` in the tour
  file, `to_start_frame()` in `tour.py`, tested with pytest). Older files
  still run in plain odom.
- **Why:** no reset step to forget, the robot may be carried, and a tour
  survives a reboot. The only rule: start on the same mark, facing the same
  way.
- **Result:** 5 of 5 runs completed on `leatherback` after the change.
- **Poster:** Approach details (teach and repeat); Discussion (odometry).
- **Talking point:** "The tour is stored like directions to a person: two
  metres ahead, then one to the left, so it works from the start mark no
  matter what odometry says."

## Project 2 lessons that shaped the design

- Teleop must be remapped to `/teleop_cmd`; without it the controller
  overwrites the keyboard on `/cmd_vel` (led to decision 1).
- The Create 3 turns its bump reflexes back on after every reboot; the
  launch file disables them.
- Odometry over Wi-Fi needs best-effort ("sensor data") QoS.
- A lost "bumper released" message could halt the robot forever, so halt
  times out when hazard messages stop (same idea as decision 2).
- On `leatherback`, `/scan` once had no publisher although the lidar spun;
  restarting the robot's `rplidar.launch.py` fixed it.
- On these robots the Create 3 is behind a relay (`create3_repub`), so the
  launch cannot disable its bump reflexes ("Node not found"); the robot
  backs up briefly after a bump before the halt takes over.

These fit the poster's Discussion (comparison to expectations: simulation
vs. the real robot).
