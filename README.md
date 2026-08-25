# UA-Vehicle-State
This repo is used to get and parse the incoming data about SD vehicle (mainly Renault Twizy) from the PCAN-USB. Initially, it was merged together with [SD-VehicleInterface](https://github.com/Monash-Connected-Autonomous-Vehicle/SD-VehicleInterface). 

## Topics
- Publishers: **VehicleState** (accepting `vehicle_state_msgs::msg::Vehiclestate` as data type) -> information about the vehicle, such as steering, or pedal setpoint, etc
- Subscribers: **from_can_bus** (incoming data from the CAN).

## Requirements
- Ubuntu 22.04
- ROS2 Humble
- [ros2_socketcan](https://github.com/autowarefoundation/ros2_socketcan) (usually it comes with ROS2)
- [colcon](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html)

## Building
Go to the `src/` directory of your workspace and clone this package into it: 
```bash
cd src
git clone https://github.com/Monash-Connected-Autonomous-Vehicle/UA-Vehicle-State.git
cd ..
```
Then you can build it using:
```bash
colcon build
```

## Launch
Before launching, make sure to connect your device to the PCAN-USB first:
```bash
sudo modprobe peak_usb
sudo ip link set down can0 && sudo ip link set can0 up type can bitrate 500000
```
You can launch this package simply by:
```bash
ros2 launch vehicle_state vehicle_state_launch.xml
```

## User Manual for Twizy
To understand how the data is being parsed from the CAN, please refer to the [user manual](https://drive.google.com/file/d/1ZH0S-cUlW9QqL8Wt5bckoYfSXYeaQ8oM/view) for Twizy under the Appendix A (page 18). 
