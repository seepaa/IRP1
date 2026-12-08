# Design decisions: D.U.C.K. tour guide

A record of each design choice, the options considered, and why one was
picked. Use it for the poster (mainly Approach details, Discussion, and
Future work) and as talking points at the poster session. Each entry ends
with where it fits on the poster and a one-line talking point.

Last updated Dec 7, 2026.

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

- **Choice:** `tour.py`, `go_to_point.py`, `tour_follower.py`,
  `perception.py` and `chimes.py` have no ROS imports and are covered by
  pytest tests (60 tests). The nodes only move data between ROS and these
  functions.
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

### 21. The stop key `k` marks a stop while recording (Dec 7)

- **Problem:** during recording, marking a stop meant switching to another
  terminal and typing `mark`. Slow, and awkward in a live demo.
- **Options:** (A) a separate "mark" key; (B) the recorder treats the
  existing stop key `k` as "mark a stop here".
- **Choice:** B, on by default (`mark_on_stop_key`). The recorder listens to
  `/teleop_cmd` and marks a stop on a zero command, but only if the robot is
  at least 0.25 m (`min_stop_spacing`) from the last stop or the start. The
  `mark` service still works.
- **Why:** stopping at an exhibit and marking it are the same moment, so one
  key does both. The distance rule stops duplicates: the keyboard can send
  zero commands more than once at the same spot. Only the recorder listens,
  so outside recording `k` just stops the robot.
- **Tested:** distance rule with pytest (`should_auto_mark`); robot test
  pending.
- **Poster:** Approach details (teach phase).
- **Talking point:** "Teaching a tour is just driving it: press stop at each
  exhibit, and that spot becomes a stop."

## Recover: people in the way and people left behind

### 22. Recovery lives in the tour layer, above the reactive safety net

- **Problem:** the controller's escape spins the robot about 180 degrees
  when something is within 1 ft. A tour guide should not spin away from a
  visitor standing in its path.
- **Choice:** the tour follower notices a person earlier (0.5 m) and stops
  politely. Escape, avoid and the bump halt stay in the controller,
  unchanged, as the safety net underneath.
- **Why:** matches the 3T split. The upper layer handles the social
  situation (wait, go around), the reactive layer still guarantees safety
  if the upper layer gets it wrong.
- **Poster:** Approach details (architecture figure: three reaction
  distances, 0.5 m tour, 1 ft controller, bump halt).
- **Talking point:** "The tour layer stops for people at half a metre; the
  reflexes underneath only fire if someone gets within a foot."

### 23. Blocked path: wait, then go around

- **Options:** wait only; wait, then give up (end the tour); wait, then go
  around.
- **Choice:** stop at 0.5 m (`block_distance`). Resume once the way has
  been clear for 1 s (`clear_time`), so a person shifting their weight does
  not make the robot lurch. Still blocked after 10 s (`detour_after`):
  drive around, aiming 0.6 m (`detour_offset`) to the side with more room,
  beside the breadcrumb about 1 m further along the path, then rejoin. At
  most 2 detours per leg (`max_detours`), then keep waiting.
- **Why:** a person who does not move should not stall the tour, and the
  side choice uses the lidar's left and right distances. The skip-ahead
  rule (decision 14) already handles rejoining the path.
- **Design change:** the first plan was to let the controller's avoid
  behavior steer around. It cannot: avoid only reacts within 1 ft, and the
  demo launches with `forward_speed:=0.0`. So the follower drives the detour
  itself with the same go-to-point steering.
- **Bug found in testing:** at the moment a detour starts, the person is
  still 0.4 m ahead, so the detour immediately counted as blocked again.
  Fix: during a detour only 0.3 m counts as blocked
  (`detour_block_distance`). A unit test covers it.
- **Poster:** Approach details (state diagram gains BLOCKED and DETOUR);
  Results (failure-case tests); Discussion.
- **Talking point:** "If someone stands in the way, the robot waits ten
  seconds, then politely goes around on the side with more room."

### 24. Simple lidar sectors, not a leg detector

- **Options:** an existing people detector (a ROS 2 port of the ROS 1
  `leg_detector` exists, for ROS 2 Foxy); or the closest lidar return in
  four sectors around the robot (front, left, right, rear).
- **Choice:** sectors (`perception.py`, unit tested): front within 20
  degrees, sides 30 to 90 degrees, rear within 30 degrees of straight back.
  Beam angles are rotated by the lidar's mounting angle from TF. A
  `blanked` list ignores angles the robot's own parts block (for example
  the sensor tower posts), measured on the robot.
- **Why:** the leg detector targets an older ROS 2 release and an old
  OpenCV, which is risky to port this week, and the software rubric scores
  lower when performance comes from existing software. Sectors are enough
  to answer "is something in front" and "is someone behind".
- **Limitation:** a wall or chair behind the robot looks like a person in
  the rear sector. Decision 26 solves this for the party check. Detecting
  legs is future work.
- **Poster:** Approach details; Related work (leg detection); Future work.

### 25. Party lost: stop and wait now, backtrack last

- **Choice:** checked only while driving between stops. If nobody is
  behind for about 3 s, stop and wait (chime "please follow"); resume when
  someone is back. Backtracking along the breadcrumbs to find the group is
  wanted, but built last, after everything else works.
- **Why:** at a stop the group gathers around the robot, not behind it, so
  checking there would cause false alarms. Waiting is simple and safe;
  backtracking adds risk during demo week.
- **Status:** waiting built and tested on the robot Dec 7 (decisions 26
  to 28). Backtracking not built.
- **Poster:** Approach details; Future work (backtracking, if not done).

### 26. Group = someone on the path just driven (Dec 7)

- **Problem:** the rear sector alone counts tables, chairs and other
  robots behind the robot as "the group" (the lab was busy with other
  TurtleBots on Dec 7).
- **Options:** only count lidar returns on the path just driven; detect
  motion between scans; detect legs.
- **Choice:** the path. `group_distance()` in `perception.py` converts each
  return behind the robot into the tour frame and counts it only if it is
  within `party_corridor` (0.4 m) of the breadcrumbs just passed. The
  check starts once the robot is `party_distance` into the tour.
- **Why:** the robot drove through that space moments ago, so it was free;
  anything on it now moved in, which is someone following. Simple, pure
  Python, unit tested, and no existing people detector needed. Motion
  detection needs every scan moved into the odom frame and loses people
  who stand still; leg detection is research-level for this week.
- **Limitation:** people walking beside the path, not on it, are not
  counted.
- **Poster:** Approach details; Discussion.
- **Talking point:** "The robot uses its own path as a map of free space
  to tell people from furniture."

### 27. Party distance 1.5 m: ducks in a row (Dec 7)

- **Options:** 2.5 m (first suggestion) or 1.5 m.
- **Choice:** 1.5 m, Kiara's choice: the room is small, and a close line
  behind the robot fits the D.U.C.K. "ducks in a row" theme.
- **Evidence:** on the robot, a person following read 0.5 to 0.9 m, and
  dropping back read 1.6 to 2.2 m in the rear sector, so 1.5 m separates
  them.
- **Poster:** Approach details; theme.

### 28. Resume only after someone is back for 1 s (Dec 7)

- **Problem found on the robot:** a person lingering near 1.5 m flickered
  in and out of range, so the robot stopped, resumed after 1 s, and
  stopped again.
- **Options:** require a steady 1 s presence; or a closer resume distance
  (1.0 m) than the stop distance (1.5 m).
- **Choice:** steady 1 s (`party_resume_after`), Kiara's choice; the same
  idea as the 1 s `clear_time` for a blocked path.
- **Result:** next run, lingering at 1.5 m gave one wait and a clean
  resume; the 20 s give-up also worked.
- **Poster:** Discussion (simulation vs. real robot); failure table.

### 29. Chimes for the moments a visitor needs to notice (Dec 7)

- **Choice (Kiara):** sound only where the robot's behavior changes in a
  way people should notice: "uh oh" when the path is blocked, "uh oh" then
  "quack quack" when someone lags behind and it waits, a happy rise when
  the group catches up, "uh oh" when it gives up after 20 s, and a jingle
  at the end. No chime at ordinary stops.
- **How:** tunes are plain data in `chimes.py` (pitch in Hz, length in s),
  mapped from tour events, tested with pytest (pitches 200 to 2000 Hz,
  every event under 2 s); the tour runner publishes them on `/cmd_audio`.
- **Quack:** two quick high-to-low pairs (494 to 370 Hz). A deeper and a
  six-step "real duck" version were tried; Kiara kept the original.
- **Limit:** the Create 3 speaker takes only pitch and length per note, no
  waveform or filter, so character comes from pitch steps and rhythm.
- **Tool:** a browser chime board (link in the handoff) to hear and edit
  tunes and copy them back as Python or as a `ros2 topic pub` command.
- **Poster:** Approach details (human-robot interaction); D.U.C.K. theme.
- **Talking point:** "The robot quacks when its ducklings fall behind."

## Project 2 lessons that shaped the design

- Teleop must be remapped to `/teleop_cmd`; without it the controller
  overwrites the keyboard on `/cmd_vel` (led to decision 1).
- Odometry over Wi-Fi needs best-effort ("sensor data") QoS.
- A lost "bumper released" message could halt the robot forever, so halt
  times out when hazard messages stop (same idea as decision 2).
- On `leatherback`, `/scan` once had no publisher although the lidar spun;
  restarting the robot's `rplidar.launch.py` fixed it.
- Two lidar drivers once ran at once on `leatherback` (`Publisher count:
  2`); neither sent usable scans, so the tour runner got none. The
  controller did not notice, because it only waits for the first scan.
- On these robots the Create 3 is behind a relay (`create3_repub`), so the
  launch cannot disable its bump reflexes ("Node not found"); the robot
  backs up briefly after a bump before the halt takes over.

These fit the poster's Discussion (comparison to expectations: simulation
vs. the real robot).
