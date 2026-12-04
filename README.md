# ROS2 Packages for Ranger Robot

This repository contains ROS2 support packages for the Ranger robot bases to provide a ROS interface to the robot.

## Supported hardware

* Ranger Mini V1.0
<img src="./docs/ranger_mini_v1.png" width="350" />

* Ranger Mini V2.0 and V3.0
<img src="./docs/ranger_mini_v2.png" width="350" />

* Ranger
<img src="./docs/ranger.png" width="300" />

## Build the package

1. Install dependencies

```bash
sudo apt install libasio-dev libboost-all-dev
```

2. Clone and build the packages in a workspace

```bash
mkdir -p ~/agilex_ws/src
cd ~/agilex_ws/src
git clone https://github.com/agilexrobotics/ugv_sdk.git
git clone -b jazzy https://github.com/S-abk/ranger_ros2.git
cd ..
colcon build
```
### Usage

3. Setup CAN-To-USB adapter

* Enable gs_usb kernel module(If you have already added this module, you do not need to add it)
    ```bash
    sudo modprobe gs_usb
    ```
    
* first time using ranger-ros package
   ```bash
   sudo bash ./src/ranger_ros2/ranger_bringup/scripts/setup_can2usb.bash
   ```
   
* if not the first time using ranger-ros package(Run this command every time you turn off the power) 
   ```bash
   sudo bash ./src/ranger_ros2/ranger_bringup/scripts/bringup_can2usb.bash
   ```
   
* Testing command
    ```bash
    # receiving data from can0
    candump can0
    ```

4. Launch ROS2 nodes

* Start the base node for ranger

    ```bash
    ros2 launch ranger_bringup ranger.launch.xml #for ranger
    ```

* Start the base node for ranger_mini_v1

    ```bash
    ros2 launch ranger_bringup ranger_mini_v1.launch.xml #for ranger_mini 1.0
    ```

* Start the base node for ranger_mini_v2

    ```bash
    ros2 launch ranger_bringup ranger_mini_v2.launch.xml #for ranger_mini 2.0
    ```

* Start the base node for ranger_mini_v3

    ```bash
    ros2 launch ranger_bringup ranger_mini_v3.launch.xml #for ranger_mini 3.0
    ```
    
* Start the keyboard tele-op node

    ```bash
    ros2 run teleop_twist_keyboard teleop_twist_keyboard
    ```

## ROS interface

### Parameters

* port_name (string): **can0**
* robot_model (string): **ranger**/ranger_mini_v1/ranger_mini_v2/ranger_mini_v3
* update_rate (int): **50**
* base_frame (string): **base_link**
* odom_frame (string): **odom**
* publish_odom_tf (bool): **false** (the launch files' default too); when true, the odometry
  transform from `odom_frame` to `base_frame` is broadcast on /tf
* odom_topic_name (string): **odom**
* zero_command_keeps_mode (bool): **false**
* arc_steering_inner_angle (bool): **true**

#### Behaviour parameters

Both are read once at start-up and printed in the node's start-up line. With
`zero_command_keeps_mode` false and `arc_steering_inner_angle` false, a zero twist and an arc are
sent as in earlier versions of this driver. Neither parameter changes the odometry, a topic or a
message.

* **zero_command_keeps_mode** changes what a zero twist sends.
  * Off (default): a zero twist sends Ackermann mode with speed 0 and steering 0. The base returns
    its wheels to straight at every stop, including after a sideways move or a spin.
  * On: a zero twist keeps the mode the base reports, if it is oblique or spin, with speed 0. In
    oblique mode it also keeps the measured wheel angle. Any other reported mode gets the default
    stop. The wheels stay turned while the base is idle, and the swing back happens at the start
    of the next move in another mode, before the base moves.
  * Not yet tried on a real base.

* **arc_steering_inner_angle** changes the steering value sent for an arc (Ackermann mode, no
  sideways part, radius R = |linear.x| / |angular.z| at or above the minimum turn radius).
  * On (default): the inner wheels' angle for a turn centre at R,
    `atan((wheelbase / 2) / (R - track / 2))`, is sent (0.293 rad at 1 m on the Ranger Mini 3.0).
    Sign, speed and mode are the same as with it off. The 40 degree bound and the
    `max_steer_angle_ackermann` clamp apply. Because the inner angle is larger, the clamp can act
    where it does not with the central angle. The default applies to every `robot_model`; with
    this repository's parameters the clamp acts for commanded radii between the spin threshold and
    0.542 m on the Ranger Mini 2.0 and 3.0 (from 0.476 m) and about 1.04 m on the Ranger (from
    0.810 m), and those arcs are driven at about the upper radius; on the Ranger Mini 1.0 it never
    acts. Whenever the bound or the clamp widens an arc, the node logs a warning (at most every
    5 s) naming the commanded radius and the radius the steering sent stands for.
  * Off: the central angle `atan((wheelbase / 2) / R)` is sent, as in earlier versions of this
    driver. A base whose firmware puts its inner wheels at the value sent turns about
    R + track / 2 instead of R.
  * Measured on a Ranger Mini 3.0 (one base, firmware version unknown), whose firmware puts the
    inner wheels at the value sent: with the parameter on, 1 m arcs at 0.05 and 0.10 m/s, forward
    and backward, to either side, turned at 0.96 to 1.03 of the commanded curvature, depending on
    the run and on how the path is measured; the wheels' angles (inner 0.292 to 0.293 rad, outer
    0.205 to 0.206 rad) put the turn centre within 0.6 % of 1 m. With it off, the same arc turned
    at 0.84 to 0.85 of the commanded curvature (about 1.18 m). Arcs
    commanded at 0.5 m were driven at about 0.54 m. Whether another firmware converts the value
    itself is unknown, so check the turn radius at low speed on a new base, and set the parameter
    to false if the base turns tighter than commanded.
  * The simulation messenger (`ranger_mini_v3_sim_messenger`) has the same parameter with the same
    default.

### Published topics

* /system_state (ranger_msgs::SystemState)
* /motion_state (ranger_msgs::MotionState)
* /motion_feedback (ranger_msgs::MotionFeedback)
* /actuator_state (ranger_msgs::ActuatorStateArray)
* /odom (nav_msgs::Odometry)
* /battery_state (sensor_msgs::BatteryState)

### Subscribed topics

* /cmd_vel (geometry_msgs::Twist)

### Services
