#include "can_spoofer.h"

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);

    // Read config from a throwaway node, since the scenario has to be resolved
    // before CanSpoofer can be constructed.
    std::string scenario_name;
    int interval_ms;
    {
        auto config = std::make_shared<rclcpp::Node>("can_spoofer");
        scenario_name = config->declare_parameter<std::string>("scenario", "ramp");
        interval_ms = config->declare_parameter<int>("interval_ms", 5);
    }

    auto scenario = g_Scenarios.find(scenario_name);
    if (scenario == g_Scenarios.end()) {
        RCLCPP_FATAL(
            rclcpp::get_logger("can_spoofer"),
            "Unknown scenario '%s'", scenario_name.c_str()
        );
        rclcpp::shutdown();
        return 1;
    }

    RCLCPP_INFO(
        rclcpp::get_logger("can_spoofer"),
        "Running scenario '%s' every %dms", scenario_name.c_str(), interval_ms
    );

    rclcpp::spin(std::make_shared<CanSpoofer>(
        scenario->second,
        std::chrono::milliseconds(interval_ms)
    ));
    rclcpp::shutdown();
    return 0;
}
