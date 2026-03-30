## Setup

```bash
cd /opt/ws
colcon build --packages-select lab3 lab5
source install/setup.bash
```

---
### 3. Launch and test
In one terminal:
```bash
ros2 launch lab5 obstacle_avoidance_bringup.launch.py
```
In the second terminal:
```bash
ros2 launch lab5 obstacle_avoidance.py
```
TurtleBot3 spawns at (0, 0) in the room.

### 4. Tune parameters

Use `goal_x`, `goal_y` and your algorithm parameters. Example:

```bash
ros2 run lab5 obstacle_avoidance --ros-args -p goal_x:=2.0 -p goal_y:=-2.0
```
