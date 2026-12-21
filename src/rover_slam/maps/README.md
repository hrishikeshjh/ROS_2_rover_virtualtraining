# Saved Maps

No SLAM map is committed yet because Gazebo Harmonic + `slam_toolbox` have not been run in this environment yet (no synthetic/fake map is checked in).

After starting the Docker simulation and running mapping mode:

```bash
# Terminal 1 (inside container)
ros2 launch rover_bringup mapping.launch.py

# Terminal 2 (drive through all 4 rooms and revisit the Living Room for loop closure)
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# Terminal 3 (save the occupancy grid)
ros2 run nav2_map_server map_saver_cli -f src/rover_slam/maps/apartment_map
```

Rebuild/install after saving so `rover_navigation` and `rover_bringup` pick up the new map:

```bash
colcon build --packages-select rover_slam --symlink-install
```
