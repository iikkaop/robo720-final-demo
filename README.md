# ROBO.720 Final Demo Repository

Includes ROS 2 package for ROBO.720 final demo. Repository is modified version of the [tau-alma/robo720_2026](https://github.com/tau-alma/robo720_2026/)

Launch final demo package (Franka + Inverse Dynamics Template Controller & Gripper Action Controller & Wrist Camera):
```bash
ros2 launch final_demo robot.launch.py
```

Run demo commander:
```bash
ros2 run final_demo commander.py 
```

### Pick-and-stack sequence

The robot scans the pick table for ArUco markers.

Spawn box with ArUco marker using `spawn_pick_box` service:
```bash
ros2 service call /spawn_pick_box std_srvs/srv/Trigger '{}'
```

Each call spawns one box at a random position within a 30 × 30 cm area on the source table, with a yaw between −90° and +90°.

1. The robot detects the first box using its marker, picks it up, and places it on the target table.
2. It resumes scanning the pick table. Call the service again to spawn a second box.
3. The robot picks up the second box and stacks it on the first, using the first box’s marker to estimate the placement pose.






