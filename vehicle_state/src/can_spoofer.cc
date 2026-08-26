#include "can_spoofer.h"

CanSpoofer::CanSpoofer(Scenario scenario, std::chrono::milliseconds interval) : Node("CanSpoofer"), m_scenario(scenario) {
    // Set up a publisher that publishes every "interval" milliseconds to "from_can_bus"
    this->can_pub_ = this->create_publisher<can_msgs::msg::Frame>(
        "from_can_bus",
        100
    );

    this->pub_timer_ = this->create_wall_timer(
        interval,
        std::bind(&CanSpoofer::PublishFakeCanData, this)
    );
    
};

void CanSpoofer::PublishFakeCanData() {
    std::vector<can_msgs::msg::Frame> data;

    // Generate fake data for this tick
    m_scenario(tick, data);

    for (auto& frame : data) {
        can_pub_->publish(frame);
    }

    // Increment tick
    tick++;
}
