#ifndef CAN_PARSER_H_
#define CAN_PARSER_H_

#include "rclcpp/rclcpp.hpp"
#include "can_msgs/msg/frame.hpp"
#include "vehicle_state_msgs/msg/vehiclestate.hpp"
#include "helper.h"

#include <memory>
#include <functional>
#include <chrono>

class CanParser : public rclcpp::Node {
    public:
        CanParser();
        
    private:
        rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr received_CANRx_sub_;
        rclcpp::Publisher<vehicle_state_msgs::msg::Vehiclestate>::SharedPtr vehicle_state_pub_;
        rclcpp::TimerBase::SharedPtr pub_timer_;

        // Vehicle's States
        vehicle_state_msgs::msg::Vehiclestate vehicle_states_;

        void ReceivedCANRxCallback(const std::shared_ptr<can_msgs::msg::Frame> msg);
        void PublishVehicleStateCallback();
};

#endif