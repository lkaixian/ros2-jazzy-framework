# Quickstart: one laptop, one command per job

Every terminal starts with `cd ~/ros2-jazzy-framework && source env.sh`. Rebuild only after a code change: `colcon build --symlink-install`, then `source env.sh`.
Stop everything first, every time: `tools/stop_all.sh` (one Ctrl+C, wait for "stopped"; the arm parks itself, up to 2 minutes). Keep a hand on the e-stop.
Add `--list` to any `start.sh` line to print the commands without starting anything. Logs: `/tmp/robot_start/*.log`.

## 1. Map the arena (once; skip if the map is already in ~/maps)
```bash
tools/map_session.sh arena1        # drive with the keys shown, come back to the start spot, Ctrl+C: saves ~/maps/arena1.yaml
```
Receptionist and Carry My Luggage use this map. Restaurant builds its own map live (no map needed).

## 2. Save the places (once per map)
```bash
tools/map_session.sh --nav arena1 0,0,0      # robot at the spot where the mapping run started (x,y,yaw)
python3 tools/place_here.py door             # drive/push the robot to the door, run this; same for living_room, start
```
A room as a region (3+ corners, go round in order): stand at each corner and run `python3 tools/place_here.py --corner living_room` (then `--corner bedroom` ...; `--reset` at the first corner starts a region over). A task that says `living_room` then drives to a free point inside it.
(Or put the numbers in `src/framework_bringup/param/places.yaml`; no rebuild.) Stop with `tools/stop_all.sh` when done.

### Search a region for a person/object (BT)
`go_find_person place=living_room` / `go_find_object place=living_room label=chair`: drive into the region, turn up to 3 quarter turns looking, say so and FAIL if nothing is seen. Only ONE stop point per region (it tries the next inside point only if the first is unreachable); there is no sweep over the whole polygon. For a big room save two or three spots (`place_here.py living_room_a`, `living_room_b`) and chain the macro with a Fallback. Try it by hand with the stack running: `python3 tools/edu/run_macro.py go_find_person place=living_room`.

## 3. Enrol the host's face (Receptionist, after the host name is announced)
Start the task WITHOUT `--move` (the robot stays still), then in a second terminal:
```bash
tools/start.sh task edu_reception --map ~/maps/arena1.yaml --host John --drink milk --pron he
python3 tools/edu/run_macro.py enroll_host host=John     # host sits 1.5-3 m in front of the camera, face visible
ls faces/                                                # John.npy must be there; delete stray files (e.g. faces/not.npy)
```

## 4. Receptionist
```bash
tools/start.sh task edu_reception --move --rviz --map ~/maps/arena1.yaml --pose 0.56,-2.63,1.52 --host John --drink milk --pron he
```
Type `go` when asked. Say "start the task". `--pose` = where the robot stands (x,y,yaw as in places.yaml `start`).
Drop `--move` for a dry run (it speaks and decides, wheels do not move).

## 5. Carry My Luggage ("help me carry")
```bash
tools/start.sh task edu_luggage --move --rviz --map ~/maps/arena1.yaml --pose 0.56,-2.63,1.52
```
Say "start the task", point at the bag, say "follow me", walk. Say "stop" (or hold a hand up) when you arrive.

## 6. Restaurant
```bash
tools/start.sh task restaurant --move --rviz
```
Robot starts at the Kitchen-bar (this spot is remembered). Say "start the task", then wave as a customer.
Menu words are in `src/framework_bringup/param/vocab.yaml` (placeholder list: put the real menu in it).

## Always
- Arm on/off: `live:` under arm_extension_node in `src/framework_bringup/param/extensions.yaml` (false = plans only, prints `DRY:`).
- Stuck or slow drive: `python3 tools/nav_trace.py 45` in a second terminal during the drive; send the printout.
- Two e-stop readers fight over `/dev/estop`: `tools/stop_all.sh` fixes it.
