#include <gtest/gtest.h>

#include "can_parser.h"
#include "helper.h"

#include <algorithm>
#include <chrono>

using namespace std::chrono_literals;
using Vehiclestate = vehicle_state_msgs::msg::Vehiclestate;

namespace
{

/// A well-formed 8-byte standard frame with a zeroed payload.
can_msgs::msg::Frame makeFrame(uint32_t id)
{
    can_msgs::msg::Frame frame;
    frame.id = id;
    frame.dlc = 8;
    frame.is_extended = false;
    frame.is_rtr = false;
    frame.is_error = false;
    std::fill(frame.data.begin(), frame.data.end(), 0);
    return frame;
}

/// Percentages travel the bus as two's complement, so -100 arrives as 0x9C.
constexpr uint8_t asCanByte(int8_t percent)
{
    return static_cast<uint8_t>(percent);
}

}  // namespace

// ---------------------------------------------------------------------------
// parseSpeed: pure, so it can be exercised without any ROS runtime.
// ---------------------------------------------------------------------------

TEST(ParseSpeed, PrefersHighResolutionWhenNonZero)
{
    auto frame = makeFrame(StreetDrone_Data_1);
    frame.data[0] = 200;   // low-res would decode to 100 kph
    frame.data[6] = 0x00;
    frame.data[7] = 30;    // high-res says 30 kph

    Vehiclestate state;
    parseSpeed(frame, state);

    EXPECT_NEAR(state.speed_actual, 30.0 * HelperConstants::KPH_TO_MPS, 1e-9);
}

TEST(ParseSpeed, FallsBackToLowResolutionWhenHighResolutionIsZero)
{
    auto frame = makeFrame(StreetDrone_Data_1);
    frame.data[0] = 60;    // 60 * 0.5 = 30 kph
    frame.data[6] = 0x00;
    frame.data[7] = 0x00;

    Vehiclestate state;
    parseSpeed(frame, state);

    EXPECT_NEAR(state.speed_actual, 60.0 * HelperConstants::SPEED_RESOLUTION * HelperConstants::KPH_TO_MPS, 1e-9);
}

TEST(ParseSpeed, CombinesHighResolutionBytesBigEndian)
{
    auto frame = makeFrame(StreetDrone_Data_1);
    frame.data[6] = 0x01;  // 0x012C == 300
    frame.data[7] = 0x2C;

    Vehiclestate state;
    parseSpeed(frame, state);

    EXPECT_NEAR(state.speed_actual, 300.0 * HelperConstants::KPH_TO_MPS, 1e-9);
}

TEST(ParseSpeed, StandstillDecodesToZero)
{
    auto frame = makeFrame(StreetDrone_Data_1);

    Vehiclestate state;
    parseSpeed(frame, state);

    EXPECT_DOUBLE_EQ(state.speed_actual, 0.0);
}

// ---------------------------------------------------------------------------
// Frame dispatch. The switch lives in CanParser's private subscription
// callback, so it is driven through the node's topics rather than called
// directly.
// ---------------------------------------------------------------------------

class CanParserNodeTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        parser_ = std::make_shared<CanParser>();
        probe_ = std::make_shared<rclcpp::Node>("can_parser_test_probe");

        can_pub_ = probe_->create_publisher<can_msgs::msg::Frame>("from_can_bus", 100);
        state_sub_ = probe_->create_subscription<Vehiclestate>(
            "VehicleState", 100,
            [this](Vehiclestate::SharedPtr msg) {
                last_state_ = *msg;
                received_ = true;
            });

        executor_.add_node(parser_);
        executor_.add_node(probe_);

        ASSERT_TRUE(waitForDiscovery()) << "publisher and subscriber never matched";
    }

    void TearDown() override
    {
        executor_.remove_node(probe_);
        executor_.remove_node(parser_);
    }

    /// Both endpoints must match before a published frame can be delivered.
    bool waitForDiscovery(std::chrono::milliseconds timeout = 5s)
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (can_pub_->get_subscription_count() > 0 &&
                state_sub_->get_publisher_count() > 0) {
                return true;
            }
            executor_.spin_some(10ms);
        }
        return false;
    }

    /// Publish a frame, then keep spinning well past the node's 5 ms publish
    /// timer so that last_state_ is guaranteed to post-date the frame.
    bool publishAndSettle(const can_msgs::msg::Frame & frame,
                          std::chrono::milliseconds settle = 300ms)
    {
        received_ = false;
        can_pub_->publish(frame);

        const auto deadline = std::chrono::steady_clock::now() + settle;
        while (std::chrono::steady_clock::now() < deadline) {
            executor_.spin_some(5ms);
        }
        return received_;
    }

    std::shared_ptr<CanParser> parser_;
    rclcpp::Node::SharedPtr probe_;
    rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_pub_;
    rclcpp::Subscription<Vehiclestate>::SharedPtr state_sub_;
    rclcpp::executors::SingleThreadedExecutor executor_;

    Vehiclestate last_state_;
    bool received_ = false;
};

TEST_F(CanParserNodeTest, Control1DecodesRequestLimits)
{
    auto frame = makeFrame(StreetDrone_Control_1);
    frame.data[2] = asCanByte(100);   // steer_request_max
    frame.data[3] = asCanByte(-100);  // steer_request_min
    frame.data[4] = asCanByte(75);    // torque_request_max
    frame.data[5] = asCanByte(-50);   // torque_request_min

    ASSERT_TRUE(publishAndSettle(frame));

    EXPECT_EQ(last_state_.steer_request_max, 100);
    EXPECT_EQ(last_state_.steer_request_min, -100);
    EXPECT_EQ(last_state_.torque_request_max, 75);
    EXPECT_EQ(last_state_.torque_request_min, -50);
}

TEST_F(CanParserNodeTest, Control1DecodesAutomationFlags)
{
    auto frame = makeFrame(StreetDrone_Control_1);
    // available + granted for both actuators, saturated for neither.
    frame.data[7] = 0x01 | 0x02 | 0x10 | 0x20;

    ASSERT_TRUE(publishAndSettle(frame));

    EXPECT_TRUE(last_state_.steer_automation_available);
    EXPECT_TRUE(last_state_.steer_automation_granted);
    EXPECT_FALSE(last_state_.steer_automation_saturated);
    EXPECT_TRUE(last_state_.torque_automation_available);
    EXPECT_TRUE(last_state_.torque_automation_granted);
    EXPECT_FALSE(last_state_.torque_automation_saturated);
}

TEST_F(CanParserNodeTest, Control1DecodesSaturationFlagsIndependently)
{
    auto frame = makeFrame(StreetDrone_Control_1);
    frame.data[7] = 0x04 | 0x40;  // saturated only

    ASSERT_TRUE(publishAndSettle(frame));

    EXPECT_FALSE(last_state_.steer_automation_available);
    EXPECT_FALSE(last_state_.steer_automation_granted);
    EXPECT_TRUE(last_state_.steer_automation_saturated);
    EXPECT_FALSE(last_state_.torque_automation_available);
    EXPECT_FALSE(last_state_.torque_automation_granted);
    EXPECT_TRUE(last_state_.torque_automation_saturated);
}

TEST_F(CanParserNodeTest, Data1DecodesActuals)
{
    auto frame = makeFrame(StreetDrone_Data_1);
    frame.data[1] = asCanByte(-40);  // steer_setpoint
    frame.data[3] = asCanByte(80);   // torque_setpoint
    frame.data[4] = asCanByte(65);   // pedal_actual
    frame.data[5] = asCanByte(20);   // brake_actual
    frame.data[6] = 0x00;
    frame.data[7] = 25;              // 25 kph

    ASSERT_TRUE(publishAndSettle(frame));

    EXPECT_EQ(last_state_.steer_setpoint, -40);
    EXPECT_EQ(last_state_.torque_setpoint, 80);
    EXPECT_EQ(last_state_.pedal_actual, 65);
    EXPECT_EQ(last_state_.brake_actual, 20);
    EXPECT_NEAR(last_state_.speed_actual, 25.0 * HelperConstants::KPH_TO_MPS, 1e-6);
}

TEST_F(CanParserNodeTest, UnhandledIdLeavesStateUntouched)
{
    auto known = makeFrame(StreetDrone_Data_1);
    known.data[1] = asCanByte(55);
    known.data[7] = 10;
    ASSERT_TRUE(publishAndSettle(known));
    ASSERT_EQ(last_state_.steer_setpoint, 55);

    // 0x101 sits in the same StreetDrone block but is not handled.
    auto unhandled = makeFrame(0x101);
    std::fill(unhandled.data.begin(), unhandled.data.end(), 0xFF);
    ASSERT_TRUE(publishAndSettle(unhandled));

    EXPECT_EQ(last_state_.steer_setpoint, 55);
    EXPECT_NEAR(last_state_.speed_actual, 10.0 * HelperConstants::KPH_TO_MPS, 1e-6);
}

TEST_F(CanParserNodeTest, ControlAndDataFramesPopulateDisjointFields)
{
    auto control = makeFrame(StreetDrone_Control_1);
    control.data[2] = asCanByte(90);
    control.data[7] = 0x01 | 0x10;
    ASSERT_TRUE(publishAndSettle(control));

    auto data = makeFrame(StreetDrone_Data_1);
    data.data[3] = asCanByte(-30);
    data.data[7] = 40;
    ASSERT_TRUE(publishAndSettle(data));

    // The Data_1 frame must not have disturbed anything Control_1 set.
    EXPECT_EQ(last_state_.steer_request_max, 90);
    EXPECT_TRUE(last_state_.steer_automation_available);
    EXPECT_TRUE(last_state_.torque_automation_available);
    EXPECT_EQ(last_state_.torque_setpoint, -30);
    EXPECT_NEAR(last_state_.speed_actual, 40.0 * HelperConstants::KPH_TO_MPS, 1e-6);
}

int main(int argc, char ** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
