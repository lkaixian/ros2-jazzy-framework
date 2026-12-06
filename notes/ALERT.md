check all the accessiories of the robot

cd ~/ros2-jazzy-framework && source env.sh
ros2 launch framework_bringup edu_luggage.launch.py map:=$HOME/maps/receptionist.yaml initial_pose:=2.92,1.71,0.11 rviz:=true dry_run:=false
say "start the tasks" to robot and walk slowly with 1 step 2s

cd ~/ros2-jazzy-framework && source env.sh
tools/start.sh task edu_reception --move --rviz --map ~/maps/receptionist.yaml --pose 0.40,0.43,-3.03 --host David --drink coke --pron he --interest photographysay say say "start the tasks" to robot

Frequency
- controller_frequency: 10.0 => 20.0 (line 73)
- update_frequency / publish_frequency for the local costmap, 5.0 / 2.0 (lines 127–128)
- update_frequency / publish_frequency for the global costmap, 1.0 / 1.0 (lines 172–173)
- expected_planner_frequency: 20.0 (line 220)
- cycle_frequency: 10.0 for the behavior server (line 246)
- smoothing_frequency: 10.0 for the velocity smoother (line 278). It follows controller_frequency, so change the two together.

Safety
- footprint in both costmaps (lines 135 and 176). It includes the folded arm 0.30 m ahead, and the arm half-width of 0.10 is an assumption.
- inflation_radius: 0.55 => 0.45 in both costmaps (lines 140 and 210)
- cost_scaling_dist: 0.55 => 0.45 (line 118). It must not exceed inflation_radius.
- max_velocity: [0.4, 0.0, 1.0] for the velocity smoother (line 282)
- The FootprintApproach polygon in the collision monitor (line 302)
- Speed limits also come from cmd_vel_mux, which clamps everything.

Accuracy
- xy_goal_tolerance: 0.15 (line 90)
- yaw_goal_tolerance: 0.25 (line 91)
- transform_tolerance appears at several places (lines 42, 108, 261 and 297), and failure_tolerance: 0.3 is at line 78. The planner's tolerance: 0.5 is at line 225.
