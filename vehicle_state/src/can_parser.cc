#include "can_parser.h"

using std::placeholders::_1;
using namespace std::chrono_literals;

CanParser::CanParser() : Node("vehicle_state") {
    this->received_CANRx_sub_ = this->create_subscription<can_msgs::msg::Frame>(
        "from_can_bus", 
        100, 
        std::bind(&CanParser::ReceivedCANRxCallback, this, _1)
    );

    this->vehicle_state_pub_ = this->create_publisher<vehicle_state_msgs::msg::Vehiclestate>(
        "VehicleState",
        100
    );
    this->pub_timer_ = this->create_wall_timer(
        5ms, // 5ms gives loop rate of 200Hz, and SD vehicle only operate on that frequency. Refer to the manual.
        std::bind(&CanParser::PublishVehicleStateCallback, this)
    );
}

void CanParser::ReceivedCANRxCallback(const std::shared_ptr<can_msgs::msg::Frame> msg) {
    can_msgs::msg::Frame frame = *(msg.get());

    // Check which kind of frame we have received and update data accordingly

    // Refer to the user manual
    RCLCPP_DEBUG_STREAM(this->get_logger(), "Frame ID: " << std::hex << frame.id);
    switch (frame.id) {
        case SD_CAN_ID::StreetDrone_Control_1:
            this->vehicle_states_.steer_request_max = frame.data[2];
            this->vehicle_states_.steer_request_min = frame.data[3];
            this->vehicle_states_.torque_request_max = frame.data[4];
            this->vehicle_states_.torque_request_min = frame.data[5];

            this->vehicle_states_.steer_automation_available = frame.data[7] & 0x01; // 0000'0001 (bit 56)
            this->vehicle_states_.steer_automation_granted = frame.data[7] & 0x02; // 0000'0010 (bit 57)
            this->vehicle_states_.steer_automation_saturated = frame.data[7] & 0x04;

            this->vehicle_states_.torque_automation_available = frame.data[7] & 0x10; // 0001'0000 (bit 60)
            this->vehicle_states_.torque_automation_granted = frame.data[7] & 0x20; // 0010'0000 (bit 61)
            this->vehicle_states_.torque_automation_saturated = frame.data[7] & 0x40;
            break;

        case SD_CAN_ID::StreetDrone_Data_1:
            parseSpeed(frame, this->vehicle_states_);
            this->vehicle_states_.steer_setpoint = frame.data[1];
            this->vehicle_states_.torque_setpoint = frame.data[3];
            this->vehicle_states_.pedal_actual = frame.data[4];
            this->vehicle_states_.brake_actual = frame.data[5];
            break;
        
        default:
            break;
    }
}

void CanParser::PublishVehicleStateCallback() {
    this->vehicle_state_pub_->publish(this->vehicle_states_);
}
