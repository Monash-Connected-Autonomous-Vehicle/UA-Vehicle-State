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

## Testing without hardware
`CanSpoofer` publishes synthetic CAN frames onto `from_can_bus`, so the parser can be run with no PCAN-USB and no CAN interface:
```bash
ros2 launch vehicle_state vehicle_state_launch_test.xml
```
Select which frames it emits with `scenario:=`. Valid names are the keys of the `g_Scenarios` map in `vehicle_state/src/scenarios.cc`. add a new one by writing a `Scenario` function there and registering it in that map. Frame IDs are logged at DEBUG:
```bash
ros2 launch vehicle_state vehicle_state_launch_test.xml scenario:=<name> log_level:=DEBUG
```

## Testing 
This repository uses gtest:
```bash
colcon test --packages-select vehicle_state
colcon test-result --verbose
```

### Defining a new test
See `vehicle_state/teststest_can_decode.cc` for a reference of how to define tests

Write new tests in `vehicle_state/test/`

Add test to CMakeLists:

```cmake
if(BUILD_TESTING)
    ...
  ament_add_gtest(YOUR_TEST_NAME test/YOUR_TEST_NAME.cc
    SKIP_LINKING_MAIN_LIBRARIES
    ENV ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1
  )
  ament_target_dependencies(YOUR_TEST_NAME ${dependent_packages})
  target_link_libraries(YOUR_TEST_NAME can_parser_lib)
  ...
endif()

```

## User Manual for Twizy
To understand how the data is being parsed from the CAN, please refer to the [user manual](https://drive.google.com/file/d/1ZH0S-cUlW9QqL8Wt5bckoYfSXYeaQ8oM/view) for Twizy under the Appendix A (page 18). 
