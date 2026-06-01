robot_description — 简要启动说明

目的
- 在 Gazebo 中加载并显示机器人（使用 `gazebo_ros_control`），并在 RViz 中可视化。
- 通过 `/cmd_vel` 控制机器人运动，使用 package 内的 `mecanum_drive.py` 和 `mecanum_odom.py` 提供简单的控制与里程计。

快速开始
1) 构建工作区
   ```bash
   cd /home/rosdemo/my_robot_ws
   catkin_make
   source devel/setup.bash
   ```

2) 启动仿真（Gazebo + robot + controllers + mecanum nodes）
   ```bash
   roslaunch robot_description sim_all.launch
   ```

3) 解除 Gazebo 暂停并给出速度命令（在另一个终端）
   ```bash
   # 解除暂停（可在 Gazebo GUI 点击）
   rostopic pub /cmd_vel geometry_msgs/Twist "{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x:0.0,y:0.0,z:0.0}}" -r 10
   ```

调试要点
- 使用 `rostopic echo /joint_states` 来确认 joint_states 在发布。
- 使用 `rostopic echo /odom` 来确认 odom 更新。
- 如果看不到 joint_states，请确认 `controller_spawner` 是否成功加载控制器（检查 `roslaunch` 输出）。

常见修复
- 如果 `joint_state_controller` 在 `/robot/joint_states` 下而不是 `/joint_states`，请检查 `launch/controller.launch` 中的 remap（本包已将 controllers 发布在根命名空间以便一致）。
