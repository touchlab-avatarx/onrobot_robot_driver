# onrobot_driver

Driver for the Onrobot 2FG7 Gripper

[Data Sheet](https://drive.google.com/file/d/1tfFRP-LclCFhrg05vA09GmZvozRFxEUy/view?usp=sharing)

## Installation

- git clone this package into the src folder of your ros2 workspace
- from the src directory run
```
vcs import onrobot_robot_driver/deps.repo
```
- run colcon build on your workspace
- ensure that your computer is on the same subnet as the gripper. Eg. 192.168.1.x



## Source Dependencies

- onrobot_2fg7_description - git@github.com:touchlab-avatarx/onrobot_2fg7_description.git
- onrobot_api - git@github.com:touchlab-avatarx/onrobot_api.git

## Implementation

Parameters

All parameters are exposed via the parameter server and have callbacks defined. These can all be
set via RMQ for testing purposes.

- address: default = 192.168.1.1
  - the default IP address of the robot
  - set in: onrobot_control.launch.py
- port: default = 502
  - the default port used by the robot
  - set in: onrobot_2fg7_description onrobot_2fg7.urdf.xacro
- force: default = 100
  - The internal force measurement from the gripper
  - set in: onrobot_2fg7_description onrobot_2fg7.ros2_control.xacro
- position_filtering: default = 1
  - low pass filter to reduce noise if needed
  - value == 1: no filtering
  - value == > 0 & < 1: filtering applied.
  - set in: onrobot_2fg7_description onrobot_2fg7.ros2_control.xacro
- velocity_filtering: default = 1
  - low pass filter to reduce noise if needed
  - value == 1: no filtering
  - value == > 0 & < 1: filtering applied.
  - set in: onrobot_2fg7_description onrobot_2fg7.ros2_control.xacro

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

