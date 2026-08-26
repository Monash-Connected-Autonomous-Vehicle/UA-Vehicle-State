#ifndef HELPER_H_
#define HELPER_H_

#include "rclcpp/rclcpp.hpp"
#include "can_msgs/msg/frame.hpp"
#include "vehicle_state_msgs/msg/vehiclestate.hpp"

// Constants
namespace HelperConstants {
    inline constexpr double KPH_TO_MPS = 0.277778;

    // MCAV note: not sure why the speeds are scaled by 1/100. This is also missing the scaling factor of 0.5 present in CAN definition.
    // the speed resolution should be 0.5 
    inline constexpr double SPEED_RESOLUTION = 0.5; // this handles the signal resolution
} // namespace

// CAN ID
enum SD_CAN_ID {
    StreetDrone_Control_1 = 0x100,
    StreetDrone_Data_1 = 0x102,
};

void inline parseSpeed(const can_msgs::msg::Frame& frame, vehicle_state_msgs::msg::Vehiclestate& vehicle_states)
{
    // Speed is 16bit, and .data is 8bit, the below processing fuses speed into a single 16bit variable. 
    uint8_t CurrentVelocity8bit = frame.data[0]; //Speed Actual kph low resolution
    /*
    Steer_Actual is frame.data[2]
    Pedal_Actual is frame.data[4]
    Brake_Actual is frame.data[5]
    */

    uint8_t speed_HR_B1 = frame.data[6];
    uint8_t speed_HR_B2 = frame.data[7];
    uint16_t CurrentVelocity16bit = (speed_HR_B1 << 8) + speed_HR_B2; // Speed Actual kph high resolution

    // To support older versions of XCU firmware which do not output high resolution speed. If high resolution speed == 0 (either standstill or does not exist) use low resolution speed.
    if(CurrentVelocity16bit == 0){
        vehicle_states.speed_actual = (CurrentVelocity8bit * HelperConstants::SPEED_RESOLUTION) * HelperConstants::KPH_TO_MPS;
    }
    else{
        vehicle_states.speed_actual = (CurrentVelocity16bit * HelperConstants::KPH_TO_MPS);
    }
}

#endif
