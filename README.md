# ROS 2 navigation implemented in C++ using **Actions**, **TF2**, and **Components**.

![Demo](RT2_Simulation_demo.gif)


The package moves the robot from the `bme_gazebo_sensors` simulation environment to user-defined target poses:

```text
x, y, theta
```

The implementation is designed for a free Gazebo environment. It does not include obstacle avoidance.

---

## Overview

The project is split into two ROS 2 components:

```text
NavigationActionServer
NavigationClientComponent
```

### NavigationActionServer

The action server is responsible for moving the robot.

It:

- receives target poses through a ROS 2 action;
- reads the current robot pose from `/odom`;
- publishes velocity commands to `/cmd_vel`;
- uses TF2 to transform the target frame into the robot frame;
- publishes feedback while the robot is moving;
- supports goal cancellation;
- returns the final robot pose as the action result.

### NavigationClientComponent

The client component contains the keyboard user interface.

It:

- lets the user send goals with `goal X Y THETA`;
- lets the user cancel the current goal;
- prints feedback and final results;
- runs the keyboard loop in a separate thread so ROS callbacks remain responsive.

---

## Navigation logic

The controller uses a simple three-phase behavior:

1. rotate toward the target position;
2. drive toward the target `(x, y)`;
3. stop and align the final `theta`.

This keeps the motion easy to understand and works well for a free environment.

---

## Packages

```text
rt2_navigation_interfaces
  action/NavigateToPose.action

rt2_navigation_assignment
  src/navigation_action_server.cpp
  src/navigation_client_component.cpp
  launch/load_navigation_components.launch.py
```

---

## Main ROS interfaces

### Action

```text
rt2_navigation_interfaces/action/NavigateToPose
```

The action goal contains:

```text
x
y
theta
```

### Topics

```text
/odom
/cmd_vel
```

### TF frames

```text
odom
base_footprint
navigation_goal
```

The target pose is published as the `navigation_goal` TF frame. The action server then uses TF2 to compute the target position relative to the robot.

---

## Dependencies

Tested with:

```text
ROS 2 Jazzy
Ubuntu 24.04
Gazebo / ros_gz
```

The robot simulation package should be cloned in the workspace:

```bash
cd <your_ros2_workspace>/src
git clone -b rt2 https://github.com/CarmineD8/bme_gazebo_sensors.git
```

---

## Build

From the workspace root:

```bash
cd <your_ros2_workspace>
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Check that the components are registered:

```bash
ros2 component types | grep rt2_navigation_assignment
```

Expected output:

```text
rt2_navigation_assignment
  rt2_navigation_assignment::NavigationActionServer
  rt2_navigation_assignment::NavigationClientComponent
```

---

## Run

The recommended execution mode keeps the component container attached to the terminal, allowing the keyboard UI to read user input.

### Terminal 1 - start Gazebo

```bash
cd <your_ros2_workspace>
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch bme_gazebo_sensors spawn_robot_ex.launch.py
```

### Terminal 2 - start the component container

```bash
cd <your_ros2_workspace>
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run rclcpp_components component_container_mt
```

Keep this terminal open. The keyboard UI will appear here after loading the client component.

### Terminal 3 - load the components with the launch file

Use the provided launch file to load both components into the already running container:

```bash
cd <your_ros2_workspace>
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rt2_navigation_assignment load_navigation_components.launch.py
```

The launch file loads:

```text
NavigationActionServer
NavigationClientComponent
```

The `use_sim_time:=true` parameter is required when running with Gazebo. The launch file uses it by default.

After the components are loaded, go back to Terminal 2 and use the keyboard UI there.

### Manual loading alternative

The same components can also be loaded manually:

```bash
cd <your_ros2_workspace>
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 component load /ComponentManager \
  rt2_navigation_assignment \
  rt2_navigation_assignment::NavigationActionServer \
  -p use_sim_time:=true

ros2 component load /ComponentManager \
  rt2_navigation_assignment \
  rt2_navigation_assignment::NavigationClientComponent \
  -p use_sim_time:=true
```

---

### Keyboard commands

After loading the components, go back to Terminal 2.

The prompt should look like this:

```text
rt2-ui>
```

Available commands:

```text
goal X Y THETA
cancel
status
help
quit
```

To send a target pose, the command must start with the exact word `goal`, followed by decimal numeric values:

```text
goal X.Y Y.Y THETA.Y
```

Use decimal notation with a dot for all three values. For example:

```text
goal 2.0 1.0 0.0
goal 6.0 3.0 1.57
```

Do not type only the numbers:

```text
2.0 1.0 0.0
```

Do not omit the `goal` keyword.

Do not use comma-separated values:

```text
goal 2.0, 1.0, 0.0
```

The correct format is:

```text
goal 2.0 1.0 0.0
```

Cancel the active goal:

```text
cancel
```

Check the client status:

```text
status
```

---

## Useful checks

Check available actions:

```bash
ros2 action list
ros2 action info /navigate_to_pose
```

Check topics:

```bash
ros2 topic list | grep odom
ros2 topic list | grep cmd_vel
```

Check TF:

```bash
ros2 run tf2_ros tf2_echo odom base_footprint
```

While a goal is active:

```bash
ros2 run tf2_ros tf2_echo base_footprint navigation_goal
```

---

## Notes

- The implementation is written in C++.
- The keyboard UI is part of the action-client component.
- The action server rejects new goals while another goal is active.
- The controller uses tolerances for position and orientation.
- The two components are registered with `RCLCPP_COMPONENTS_REGISTER_NODE`.
