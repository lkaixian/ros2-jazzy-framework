# Quickstart: one laptop, one command per job

Every terminal starts with `cd ~/ros2-jazzy-framework && source env.sh`. Rebuild only after a code change: `colcon build --symlink-install`, then `source env.sh`.
Stop everything first, every time: `tools/stop_all.sh` (one Ctrl+C, wait for "stopped"; the arm parks itself, up to 2 minutes). Keep a hand on the e-stop.
Add `--list` to any `start.sh` line to print the commands without starting anything. Logs: `/tmp/robot_start/*.log`.

## 1. Map the arena (once; skip if the map is already in ~/maps)
```bash
python3 tools/estop/estop_node.py --port /dev/estop #terminal 1
tools/map_session.sh arena1        # drive with the keys shown, come back to the start spot, Ctrl+C: saves ~/maps/arena1.yaml
tools/map_session.sh helpmecarry01
tools/map_session.sh receptionist01
```
Check the map before you leave it: `python3 tools/map_check.py ~/maps/arena1` lists the openings into unexplored space (x, y in map metres, extent): drive to any that are INSIDE the arena and look through them, run it again. While driving, `python3 tools/map_check.py --live` does the same on the map being built. Doubled or smeared walls mean a drifted loop: remap, slower, and come back to the start spot.
Receptionist and Carry My Luggage use this map. Restaurant builds its own map live (no map needed).

## 2. Save the places (once per map)
```bash
tools/map_session.sh --nav arena1 0,0,0      # robot at the spot where the mapping run started (x,y,yaw)
python3 tools/place_here.py door             # drive/push the robot to the door, run this; same for living_room, start
```
A room as a region (3+ corners, go round in order): stand at each corner and run `python3 tools/place_here.py --corner living_room` (then `--corner bedroom` ...; `--reset` at the first corner starts a region over). A task that says `living_room` then drives to a free point inside it.
(Or put the numbers in `src/framework_bringup/param/places.yaml`; no rebuild.) Stop with `tools/stop_all.sh` when done.

### Search a region for a person/object (BT)
`search_region place=living_room label=person` (label = any detector label, e.g. chair): visits up to 3 spread-out points inside the saved region, turns a full circle at each, stops at the first sighting, says so and FAILS if it sees nothing anywhere. Try it with the stack running: `python3 tools/edu/run_macro.py search_region place=living_room label=person`. `go_find_person place=X` is the quick version: one stop point, up to 3 quarter turns.

## 3. Enrol the host's face (Receptionist, after the host name is announced)
Start the task WITHOUT `--move` (the robot stays still), then in a second terminal:
```bash
tools/start.sh task edu_reception --map ~/maps/arena1.yaml --host John --drink milk --pron he
python3 tools/edu/run_macro.py enroll_host host=John     # host sits 1.5-3 m in front of the camera, face visible
ls faces/                                                # John.npy must be there; delete stray files (e.g. faces/not.npy)
```

## 4. Receptionist
```bash
tools/start.sh task edu_reception --move --rviz --map ~/maps/receptionist.yaml --pose 1.14,0.36,-2.72 --host David --drink coke --pron he --interest photography --move

tools/go.sh 
```
Before the run: `python3 tools/vlm_check.py` (five vision-model looks, all must be under 6 s). The four things said about a guest: `describe_features` in param/extensions.yaml (pose_extension_node), e.g. `'top,hair,glasses,accessories'`; no rebuild, restart the stack.
Type `go` when asked. Say "start the task". `--pose` = where the robot stands (x,y,yaw as in places.yaml `start`).
Drop `--move` for a dry run (it speaks and decides, wheels do not move).

## 5. Carry My Luggage ("help me carry")
```bash
ros2 launch framework_bringup edu_luggage.launch.py map:=$HOME/maps/receptionist.yaml initial_pose:=2.92,1.71,0.11 rviz:=true dry_run:=false
```
Say "start the task", point at the bag, say "follow me", walk. Say "stop" (or hold a hand up) when you arrive.

## 6. Restaurant
Before the test, enrol the barman (he stands 1-2 m in front of the robot, face visible): `python3 tools/edu/run_macro.py enroll_host host=Barman`. Without it the robot faces the nearest person at the bar.
```bash
tools/start.sh task restaurant --move --rviz
```
Robot starts at the Kitchen-bar (this spot is remembered). Say "start the task", then wave as a customer.
Menu words are in `src/framework_bringup/param/vocab.yaml` (placeholder list: put the real menu in it).

## Always
- Arm on/off: `live:` under arm_extension_node in `src/framework_bringup/param/extensions.yaml` (false = plans only, prints `DRY:`).
- Stuck or slow drive: `python3 tools/nav_trace.py 45` in a second terminal during the drive; send the printout.
- Two e-stop readers fight over `/dev/estop`: `tools/stop_all.sh` fixes it.

for one part, the navigation goto the kitchen not sure why it like to do huge spin, thats wasting time. Also for the pointing the position of the drinks, firstly do we even have the drinkslatest.pt loaded into the model? if so, since we can pregenerate the task, we just have 2 situation for the drink sit in between of 2 different drinks, and for left/right case just say the {drink} is next to the {drink}.

  Ran 7 shell commands

❯ also for the robot introduce the guest those right, the arm do point out, which is nice. but i think it is quite far tho? possible to shorten it?
