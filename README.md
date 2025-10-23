# zoe-can-imu

## General

The project is devoted to development of ROS2 pkg for decoding of imu data given by CAN bus.
The pkg works based on the can-ros2 interface created by [k-vaser](https://github.com/astuff/kvaser_interface)

The pkg is subscribed to the topic can_tx created by k-vaser bridge to get can-msgs from CAN-bus

 - "imu_can_interface" - decode CAN-bus msgs directly
 - "imu_node" - aggregate decoded msgs to common msgs like [sensors_msgs/msg/Imu](https://docs.ros2.org/foxy/api/sensor_msgs/msg/Imu.html)

## Geting started

```bash

ros2 launch uha-imu-zoe-can imu_can_uha.launch.py

```
