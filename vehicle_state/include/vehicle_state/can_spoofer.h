#ifndef CAN_SPOOFER_H_
#define CAN_SPOOFER_H_

#include "rclcpp/rclcpp.hpp"
#include "can_msgs/msg/frame.hpp"
#include "vehicle_state_msgs/msg/vehiclestate.hpp"
#include "helper.h"

#include <memory>
#include <functional>
#include <chrono>
#include <map>
#include <string>
#include <vector>

// Define "Scenario" to be a function that provides a vector of fake can bus frames
using Scenario = std::function<void(int tick, std::vector<can_msgs::msg::Frame>& can_output)>;
extern std::map<std::string, Scenario> g_Scenarios;

class CanSpoofer : public rclcpp::Node {
    public: 
        CanSpoofer(Scenario scenario, std::chrono::milliseconds interval_ms = std::chrono::milliseconds(5));

    private:
        Scenario m_scenario;
        rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_pub_;
        rclcpp::TimerBase::SharedPtr pub_timer_;

        void PublishFakeCanData();
        int tick = 0;

        
};

#endif
