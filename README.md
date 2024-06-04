# onrobot_driver

Driver for the Onrobot 2FG7 Gripper

## Contents

- hpp
- cpp
- controllers.yaml
- launch file

## Installation

- git clone this package into the src folder of your ros2 workspace
- run colcon build on your workspace
- ensure that your computer is on the same subnet as the gripper. Eg. 192.168.1.x

from the src directory run
```
vcs import onrobot_robot_driver/deps.repo
```

## Source Dependencies

- onrobot_2fg7_description - git@github.com:touchlab-avatarx/onrobot_2fg7_description.git
- onrobot_api - git@github.com:touchlab-avatarx/onrobot_api.git

## Implementation

- initialisation
- read
- write

- JointTrajectoryController
  - position control

Parameters

- address: default = 192.168.1.1 - set in: onrobot_control.launch.py
- port: default = 502            - set in: onrobot_2fg7_description onrobot_2fg7.urdf.xacro
- force                          - set in: onrobot_2fg7_description onrobot_2fg7.ros2_control.xacro
- position_filtering             - set in: onrobot_2fg7_description onrobot_2fg7.ros2_control.xacro
- velocity_filtering             - set in: onrobot_2fg7_description onrobot_2fg7.ros2_control.xacro

## Launch

* Launch the gripper controller:
  ```
  ros2 launch onrobot_robot_driver onrobot_control.launch.py
  ```

* launch rqt:
  ```
  rqt
  ```

  Navigate to: plugins -> Robot tools -> Joint trajectory controller

