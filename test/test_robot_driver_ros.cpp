/*
# Copyright (c) 2026 Murilo Marques Marinho
#
#    This file is part of sas_robot_driver.
#
#    sas_robot_driver is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 3 of the License, or
#    (at your option) any later version.
#
#    sas_robot_driver is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with sas_robot_driver.  If not, see <https://www.gnu.org/licenses/>.
*/

/**
 * @file test_robot_driver_ros.cpp
 * @brief Tests of the topics that Python has no bindings for, of the control loop, and of the composer.
 *
 * No robot is needed. The control loop runs a fake driver, and the composer joins fake robots.
 */

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>
#include <sas_msgs/msg/watchdog_trigger.hpp>
#include <sas_robot_driver/sas_robot_driver_client.hpp>
#include <sas_robot_driver/sas_robot_driver_ros.hpp>
#include <sas_robot_driver/sas_robot_driver_server.hpp>

#include "sas_robot_driver_ros_composer.hpp"

namespace
{

using namespace std::chrono_literals;
using Functionality = sas::RobotDriver::Functionality;
using Blacklist = sas::RobotDriverClient::MODE_BLACKLIST_FLAG;

constexpr auto TIMEOUT = 15s;

Eigen::VectorXd vec(const std::vector<double>& values)
{
    return Eigen::Map<const Eigen::VectorXd>(values.data(), static_cast<Eigen::Index>(values.size()));
}

bool equal(const Eigen::VectorXd& a, const Eigen::VectorXd& b)
{
    return a.size() == b.size() && a.isApprox(b, 1e-12);
}

/// Repeats the step until it returns true. Returns false when the time is up.
bool wait_until(const std::function<bool()>& step, const std::chrono::nanoseconds& timeout = TIMEOUT)
{
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline)
    {
        if (step())
            return true;
        std::this_thread::sleep_for(5ms);
    }
    return false;
}

/// Repeats the step for the whole duration.
void keep_doing(const std::function<void()>& step, const std::chrono::nanoseconds& duration)
{
    wait_until(
        [&step]
        {
            step();
            return false;
        },
        duration);
}

/// A robot with two joints that only exists in memory. It records what the control loop does with it.
class FakeDriver : public sas::RobotDriver
{
public:
    explicit FakeDriver(const std::shared_ptr<sas::ShutdownSignaler>& shutdown_signaler)
        : sas::RobotDriver(shutdown_signaler)
    {
        joint_limits_ = {vec({-1.0, -2.0}), vec({1.0, 2.0})};
    }

    std::atomic_bool velocities_and_torques_are_supported{true};
    std::atomic_bool can_connect{true};
    std::atomic_bool watchdog_is_running{false};

    Eigen::VectorXd get_joint_positions() override
    {
        // Called by the control loop in every iteration, that is, by the thread that starts the watchdog.
        watchdog_is_running = watchdog_thread_ != nullptr;
        return vec({0.1, 0.2});
    }
    Eigen::VectorXd get_joint_velocities() override
    {
        return velocities_and_torques_are_supported ? vec({0.3, 0.4}) : sas::RobotDriver::get_joint_velocities();
    }
    Eigen::VectorXd get_joint_torques() override
    {
        return velocities_and_torques_are_supported ? vec({0.5, 0.6}) : sas::RobotDriver::get_joint_torques();
    }

    void set_target_joint_positions(const Eigen::VectorXd& target) override
    {
        if (target.size() != 2)
            throw std::runtime_error("Incorrect vector size.");
        const std::scoped_lock lock(mutex_);
        target_positions_ = target;
    }
    void set_target_joint_velocities(const Eigen::VectorXd& target) override
    {
        if (!velocities_and_torques_are_supported)
            sas::RobotDriver::set_target_joint_velocities(target);
        const std::scoped_lock lock(mutex_);
        target_velocities_ = target;
    }
    void set_target_joint_torques(const Eigen::VectorXd& target) override
    {
        if (!velocities_and_torques_are_supported)
            sas::RobotDriver::set_target_joint_torques(target);
        const std::scoped_lock lock(mutex_);
        target_torques_ = target;
    }

    void connect() override
    {
        add_to_history("connect");
        if (!can_connect)
            throw std::runtime_error("The robot is not there.");
    }
    void initialize() override { add_to_history("initialize"); }
    void deinitialize() override { add_to_history("deinitialize"); }
    void disconnect() override { add_to_history("disconnect"); }

    Eigen::VectorXd target_positions() const
    {
        const std::scoped_lock lock(mutex_);
        return target_positions_;
    }
    Eigen::VectorXd target_velocities() const
    {
        const std::scoped_lock lock(mutex_);
        return target_velocities_;
    }
    Eigen::VectorXd target_torques() const
    {
        const std::scoped_lock lock(mutex_);
        return target_torques_;
    }
    std::vector<std::string> history() const
    {
        const std::scoped_lock lock(mutex_);
        return history_;
    }
    /// The reason of the watchdog's alarm, empty when there was none.
    std::string watchdog_alarm()
    {
        try
        {
            check_for_watchdog_exceptions();
        }
        catch (const std::exception& e)
        {
            return e.what();
        }
        return "";
    }

private:
    mutable std::mutex mutex_;
    Eigen::VectorXd target_positions_;
    Eigen::VectorXd target_velocities_;
    Eigen::VectorXd target_torques_;
    std::vector<std::string> history_;

    void add_to_history(const std::string& event)
    {
        const std::scoped_lock lock(mutex_);
        history_.push_back(event);
    }
};

class RobotDriverTest : public testing::Test
{
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }

    /// Unique in this test program, so that messages of one test never reach another one.
    std::string prefix_{std::string("test_") + testing::UnitTest::GetInstance()->current_test_info()->name()};
    std::shared_ptr<rclcpp::Node> user_node_{std::make_shared<rclcpp::Node>(prefix_ + "_user")};
};

/// The control loop of the fake driver, in its own thread as its nodes would run it in their own process.
class ControlLoopTest : public RobotDriverTest
{
protected:
    std::shared_ptr<sas::ShutdownSignaler> signaler_{std::make_shared<sas::ShutdownSignaler>()};
    std::shared_ptr<FakeDriver> driver_{std::make_shared<FakeDriver>(signaler_)};
    std::shared_ptr<rclcpp::Node> robot_node_{std::make_shared<rclcpp::Node>(prefix_ + "_robot")};
    std::unique_ptr<sas::RobotDriverROS> robot_driver_ros_;
    std::thread thread_;
    std::atomic_bool finished_{false};
    sas::RobotDriverClient client_{user_node_, prefix_};

    void start()
    {
        sas::RobotDriverROSConfiguration configuration;
        configuration.robot_driver_provider_prefix = prefix_;
        configuration.thread_sampling_time_sec = 0.005;
        configuration.watchdog_period_in_seconds = 0.0;  // Not used, the triggers have the period
        robot_driver_ros_ = std::make_unique<sas::RobotDriverROS>(robot_node_, driver_, configuration, signaler_);
        thread_ = std::thread(
            [this]
            {
                robot_driver_ros_->control_loop();
                finished_ = true;
            });
    }

    void TearDown() override
    {
        signaler_->shutdown();
        if (thread_.joinable())
            thread_.join();
    }

    /// Sends triggers until the control loop has started the watchdog.
    bool start_watchdog(const double& period, const double& maximum_delay)
    {
        return wait_until(
            [&]
            {
                client_.send_watchdog_trigger(true, period, maximum_delay);
                return driver_->watchdog_is_running.load();
            });
    }
};

/***************************************************************
 * Client and server
 ***************************************************************/

TEST_F(RobotDriverTest, TheDefaultPrefixIsTheNodeName)
{
    const auto robot_node = std::make_shared<rclcpp::Node>(prefix_ + "_robot");
    sas::RobotDriverServer server(robot_node);
    sas::RobotDriverClient client(user_node_, prefix_ + "_robot");

    EXPECT_TRUE(wait_until(
        [&]
        {
            client.send_target_joint_positions(vec({0.1, 0.2}));
            server.send_joint_states(vec({0.3, 0.4}), vec({}), vec({}));
            server.send_joint_limits({vec({-1.0, -1.0}), vec({1.0, 1.0})});
            rclcpp::spin_some(robot_node);
            rclcpp::spin_some(user_node_);
            return server.is_enabled() && client.is_enabled();
        }));

    // Also for the client, whose default is the name of its own node
    const sas::RobotDriverClient client_with_default(user_node_);
    EXPECT_EQ(client_with_default.get_topic_prefix(), user_node_->get_name());
    EXPECT_EQ(user_node_->count_publishers(prefix_ + "_user/set/target_joint_positions"), 1u);
    EXPECT_EQ(user_node_->count_subscribers(prefix_ + "_user/get/joint_states"), 1u);
}

TEST_F(RobotDriverTest, ASecondCommanderIsRefused)
{
    for (const bool use_the_default_prefix : {false, true})
    {
        SCOPED_TRACE(use_the_default_prefix ? "default prefix" : "explicit prefix");
        const std::string name = prefix_ + (use_the_default_prefix ? "_default" : "_explicit");
        const auto robot_node = std::make_shared<rclcpp::Node>(name);
        const auto server = use_the_default_prefix ? std::make_unique<sas::RobotDriverServer>(robot_node)
                                                   : std::make_unique<sas::RobotDriverServer>(robot_node, name);
        sas::RobotDriverClient first(user_node_, name);
        const sas::RobotDriverClient second(user_node_, name);

        EXPECT_TRUE(wait_until(
            [&]
            {
                first.send_target_joint_positions(vec({0.1, 0.2}));
                try
                {
                    rclcpp::spin_some(robot_node);
                }
                catch (const std::runtime_error& e)
                {
                    return std::string(e.what()).find("must be exclusively published") != std::string::npos;
                }
                return false;
            }));
        EXPECT_FALSE(server->is_enabled());
    }
}

TEST_F(RobotDriverTest, WatchdogTriggerRoundTrip)
{
    const auto robot_node = std::make_shared<rclcpp::Node>(prefix_ + "_robot");
    const sas::RobotDriverServer server(robot_node, prefix_);
    sas::RobotDriverClient client(user_node_, prefix_);

    EXPECT_FALSE(server.is_watchdog_enabled());
    EXPECT_FALSE(server.is_enabled(Functionality::Watchdog));
    EXPECT_EQ(server.get_watchdog_period(), 0.0);
    EXPECT_EQ(server.get_watchdog_maximum_acceptable_delay(), 0.0);
    EXPECT_THROW(static_cast<void>(server.get_watchdog_trigger_status()), std::runtime_error);
    EXPECT_THROW(static_cast<void>(server.get_watchdog_time_point_from_the_client()), std::runtime_error);
    EXPECT_THROW(static_cast<void>(server.get_watchdog_time_point_from_the_server()), std::runtime_error);

    for (const bool status : {true, false})
    {
        const auto before = std::chrono::system_clock::now();
        ASSERT_TRUE(wait_until(
            [&]
            {
                client.send_watchdog_trigger(status, 2.5, 0.25);
                rclcpp::spin_some(robot_node);
                return server.is_watchdog_enabled() && server.get_watchdog_trigger_status() == status;
            }));
        const auto after = std::chrono::system_clock::now();

        EXPECT_TRUE(server.is_enabled(Functionality::Watchdog));
        EXPECT_DOUBLE_EQ(server.get_watchdog_period(), 2.5);
        EXPECT_DOUBLE_EQ(server.get_watchdog_maximum_acceptable_delay(), 0.25);
        EXPECT_GE(server.get_watchdog_time_point_from_the_client(), before);
        EXPECT_GE(server.get_watchdog_time_point_from_the_server(), server.get_watchdog_time_point_from_the_client());
        EXPECT_LE(server.get_watchdog_time_point_from_the_server(), after);
    }
}

TEST_F(RobotDriverTest, ShutdownSignalRoundTrip)
{
    const auto robot_node = std::make_shared<rclcpp::Node>(prefix_ + "_robot");
    const sas::RobotDriverServer server(robot_node, prefix_);
    sas::RobotDriverClient client(user_node_, prefix_);

    EXPECT_FALSE(server.get_shutdown_signal());
    EXPECT_TRUE(wait_until(
        [&]
        {
            client.send_shutdown_signal();
            rclcpp::spin_some(robot_node);
            return server.get_shutdown_signal();
        }));
}

TEST_F(RobotDriverTest, BlacklistedModesAreRefused)
{
    const auto q = vec({0.1, 0.2});
    const Eigen::VectorXi flags = Eigen::VectorXi::Ones(2);

    sas::RobotDriverClient without_control(user_node_, prefix_, {Blacklist::JOINT_CONTROL});
    EXPECT_THROW(without_control.send_target_joint_positions(q), std::runtime_error);
    EXPECT_THROW(without_control.send_target_joint_velocities(q), std::runtime_error);
    EXPECT_THROW(without_control.send_target_joint_forces(q), std::runtime_error);
    EXPECT_THROW(without_control.send_homing_signal(flags), std::runtime_error);
    EXPECT_THROW(without_control.send_clear_positions_signal(flags), std::runtime_error);
    EXPECT_NO_THROW(without_control.send_watchdog_trigger(true));
    EXPECT_NO_THROW(without_control.send_shutdown_signal());
    // It must not count as the one publisher that may command the robot
    EXPECT_EQ(user_node_->count_publishers(prefix_ + "/set/target_joint_positions"), 0u);

    sas::RobotDriverClient without_watchdog(user_node_, prefix_, {Blacklist::WATCHDOG_CONTROL});
    EXPECT_THROW(without_watchdog.send_watchdog_trigger(true), std::runtime_error);
    EXPECT_NO_THROW(without_watchdog.send_target_joint_positions(q));

    const auto monitor_node = std::make_shared<rclcpp::Node>(prefix_ + "_monitor");
    sas::RobotDriverClient without_monitoring(monitor_node, prefix_ + "_unseen", {Blacklist::JOINT_MONITORING});
    EXPECT_EQ(monitor_node->count_subscribers(prefix_ + "_unseen/get/joint_states"), 0u);
    EXPECT_NO_THROW(without_monitoring.send_target_joint_positions(q));
    EXPECT_FALSE(without_monitoring.is_enabled());
    EXPECT_THROW(static_cast<void>(without_monitoring.get_joint_positions()), std::runtime_error);
}

/***************************************************************
 * Control loop
 ***************************************************************/

TEST_F(ControlLoopTest, ConnectsTheDriverToTheTopics)
{
    std::atomic_int callbacks{0};
    driver_->set_control_loop_callback([&callbacks] { callbacks++; });
    start();

    EXPECT_TRUE(wait_until(
        [&]
        {
            client_.send_target_joint_positions(vec({0.7, 0.8}));
            client_.send_target_joint_velocities(vec({0.9, 1.0}));
            client_.send_target_joint_forces(vec({1.1, 1.2}));
            rclcpp::spin_some(user_node_);
            return client_.is_enabled() && client_.is_enabled(Functionality::VelocityControl) &&
                   client_.is_enabled(Functionality::ForceControl) && driver_->target_positions().size() > 0 &&
                   driver_->target_velocities().size() > 0 && driver_->target_torques().size() > 0;
        }));

    EXPECT_TRUE(equal(driver_->target_positions(), vec({0.7, 0.8})));
    EXPECT_TRUE(equal(driver_->target_velocities(), vec({0.9, 1.0})));
    EXPECT_TRUE(equal(driver_->target_torques(), vec({1.1, 1.2})));
    EXPECT_TRUE(equal(client_.get_joint_positions(), vec({0.1, 0.2})));
    EXPECT_TRUE(equal(client_.get_joint_velocities(), vec({0.3, 0.4})));
    EXPECT_TRUE(equal(client_.get_joint_forces(), vec({0.5, 0.6})));
    const auto [lower, upper] = client_.get_joint_limits();
    EXPECT_TRUE(equal(lower, vec({-1.0, -2.0})));
    EXPECT_TRUE(equal(upper, vec({1.0, 2.0})));
    EXPECT_GT(callbacks, 0);
    EXPECT_FALSE(finished_);

    // Any client can end the control loop
    EXPECT_TRUE(wait_until(
        [&]
        {
            client_.send_shutdown_signal();
            return finished_.load();
        }));
    EXPECT_TRUE(signaler_->should_shutdown());
    EXPECT_EQ(driver_->history(), (std::vector<std::string>{"connect", "initialize"}));

    // The robot is released when the object goes away, not when the loop ends
    thread_.join();
    robot_driver_ros_.reset();
    EXPECT_EQ(driver_->history(), (std::vector<std::string>{"connect", "initialize", "deinitialize", "disconnect"}));
}

TEST_F(ControlLoopTest, WorksWithADriverThatOnlyHasPositions)
{
    driver_->velocities_and_torques_are_supported = false;
    testing::internal::CaptureStderr();
    start();

    EXPECT_TRUE(wait_until(
        [&]
        {
            client_.send_target_joint_velocities(vec({0.9, 1.0}));
            client_.send_target_joint_forces(vec({1.1, 1.2}));
            client_.send_target_joint_positions(vec({0.7, 0.8}));
            rclcpp::spin_some(user_node_);
            return client_.is_enabled() && equal(driver_->target_positions(), vec({0.7, 0.8}));
        }));
    EXPECT_FALSE(client_.is_enabled(Functionality::VelocityControl));
    EXPECT_FALSE(client_.is_enabled(Functionality::ForceControl));
    EXPECT_FALSE(finished_);

    // Each warning comes once, and not in every iteration
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    signaler_->shutdown();
    thread_.join();
    const std::string log = testing::internal::GetCapturedStderr();
    for (const std::string warning :
         {"The target joint velocities are not used", "The target joint forces are not used"})
    {
        EXPECT_NE(log.find(warning), std::string::npos) << log;
        EXPECT_EQ(log.find(warning), log.rfind(warning)) << log;
    }
}

TEST_F(ControlLoopTest, EndsWhenTheRobotIsNotThere)
{
    driver_->can_connect = false;
    start();
    EXPECT_TRUE(wait_until([&] { return finished_.load(); }));
    EXPECT_EQ(driver_->history(), std::vector<std::string>{"connect"});
}

TEST_F(ControlLoopTest, EndsWhenTheDriverRefusesATarget)
{
    start();
    EXPECT_TRUE(wait_until(
        [&]
        {
            client_.send_target_joint_positions(vec({0.7, 0.8, 0.9}));
            return finished_.load();
        }));
    EXPECT_EQ(driver_->target_positions().size(), 0);
}

TEST_F(ControlLoopTest, EndsWhenTheCallbackFails)
{
    driver_->set_control_loop_callback([] { throw std::runtime_error("The callback failed."); });
    start();
    EXPECT_TRUE(wait_until([&] { return finished_.load(); }));
}

TEST_F(ControlLoopTest, TheWatchdogEndsTheLoopWhenTheTriggersStop)
{
    start();
    ASSERT_TRUE(start_watchdog(1.0, 10.0));
    // Longer than the period
    keep_doing([&] { client_.send_watchdog_trigger(true, 1.0, 10.0); }, 1500ms);
    EXPECT_FALSE(finished_);
    EXPECT_EQ(driver_->watchdog_alarm(), "");

    EXPECT_TRUE(wait_until([&] { return finished_.load(); }));
    EXPECT_NE(driver_->watchdog_alarm().find("The watchdog signal was lost"), std::string::npos)
        << driver_->watchdog_alarm();
}

TEST_F(ControlLoopTest, TheWatchdogEndsTheLoopWhenTheClientAsksForIt)
{
    start();
    ASSERT_TRUE(start_watchdog(2.0, 10.0));
    EXPECT_FALSE(finished_);
    EXPECT_TRUE(wait_until(
        [&]
        {
            client_.send_watchdog_trigger(false, 2.0, 10.0);
            return finished_.load();
        }));
    EXPECT_NE(driver_->watchdog_alarm().find("The watchdog status is false"), std::string::npos)
        << driver_->watchdog_alarm();
}

TEST_F(ControlLoopTest, TheWatchdogEndsTheLoopWhenTheTriggersAreLate)
{
    // Not the client, because it always sends the current time
    const auto publisher =
        user_node_->create_publisher<sas_msgs::msg::WatchdogTrigger>(prefix_ + "_late/set/watchdog_trigger", 1);
    prefix_ += "_late";
    start();
    EXPECT_TRUE(wait_until(
        [&]
        {
            sas_msgs::msg::WatchdogTrigger trigger;
            trigger.header.stamp = rclcpp::Clock().now() - rclcpp::Duration(10s);
            trigger.status = true;
            trigger.period_in_seconds = 5.0;
            trigger.maximum_acceptable_delay_in_seconds = 0.5;
            publisher->publish(trigger);
            return finished_.load();
        }));
    EXPECT_NE(driver_->watchdog_alarm().find("The watchdog signal is delayed"), std::string::npos)
        << driver_->watchdog_alarm();
}

TEST_F(ControlLoopTest, TheWatchdogSettingsCannotChangeWhileItRuns)
{
    start();
    ASSERT_TRUE(start_watchdog(5.0, 10.0));
    EXPECT_FALSE(finished_);
    EXPECT_TRUE(wait_until(
        [&]
        {
            client_.send_watchdog_trigger(true, 6.0, 10.0);
            return finished_.load();
        }));
    EXPECT_EQ(driver_->watchdog_alarm(), "");
}

/***************************************************************
 * Composer
 ***************************************************************/

/// Two robots, with two and three joints, that only exist as servers.
class ComposerTest : public RobotDriverTest
{
protected:
    std::shared_ptr<rclcpp::Node> robots_node_{std::make_shared<rclcpp::Node>(prefix_ + "_robots")};
    sas::RobotDriverServer robot_a_{robots_node_, prefix_ + "_a"};
    sas::RobotDriverServer robot_b_{robots_node_, prefix_ + "_b"};
    std::shared_ptr<sas::ShutdownSignaler> signaler_{std::make_shared<sas::ShutdownSignaler>()};

    std::unique_ptr<sas::RobotDriverROSComposer> compose(const std::string& robot_parameter_file_path = "")
    {
        sas::RobotDriverROSComposerConfiguration configuration;
        configuration.robot_driver_client_names = {prefix_ + "_a", prefix_ + "_b"};
        configuration.override_joint_limits_with_robot_parameter_file = !robot_parameter_file_path.empty();
        configuration.robot_parameter_file_path = robot_parameter_file_path;
        return std::make_unique<sas::RobotDriverROSComposer>(configuration, user_node_, signaler_);
    }

    void robots_send_their_states()
    {
        robot_a_.send_joint_states(vec({0.1, 0.2}), vec({}), vec({}));
        robot_a_.send_joint_limits({vec({-1.0, -2.0}), vec({1.0, 2.0})});
        robot_b_.send_joint_states(vec({0.3, 0.4, 0.5}), vec({}), vec({}));
        robot_b_.send_joint_limits({vec({-3.0, -4.0, -5.0}), vec({3.0, 4.0, 5.0})});
    }

    /// initialize() waits for the robots, so it needs them to send their states at the same time.
    bool initialize(sas::RobotDriverROSComposer& composer)
    {
        std::atomic_bool initialized{false};
        std::thread thread(
            [&]
            {
                composer.initialize();
                initialized = true;
            });
        const bool in_time = wait_until(
            [&]
            {
                robots_send_their_states();
                return initialized.load();
            });
        if (!in_time)
            signaler_->shutdown();
        thread.join();
        return in_time;
    }
};

TEST_F(ComposerTest, JoinsTheRobots)
{
    const auto composer = compose();
    composer->connect();
    ASSERT_TRUE(initialize(*composer));

    EXPECT_TRUE(equal(composer->get_joint_positions(), vec({0.1, 0.2, 0.3, 0.4, 0.5})));
    const auto [lower, upper] = composer->get_joint_limits();
    EXPECT_TRUE(equal(lower, vec({-1.0, -2.0, -3.0, -4.0, -5.0})));
    EXPECT_TRUE(equal(upper, vec({1.0, 2.0, 3.0, 4.0, 5.0})));
    EXPECT_THROW(composer->set_joint_limits({lower, upper}), std::runtime_error);

    ASSERT_TRUE(wait_until(
        [&]
        {
            composer->set_target_joint_positions(vec({1.1, 1.2, 1.3, 1.4, 1.5}));
            rclcpp::spin_some(robots_node_);
            return robot_a_.is_enabled() && robot_b_.is_enabled();
        }));
    EXPECT_TRUE(equal(robot_a_.get_target_joint_positions(), vec({1.1, 1.2})));
    EXPECT_TRUE(equal(robot_b_.get_target_joint_positions(), vec({1.3, 1.4, 1.5})));

    composer->deinitialize();
    composer->disconnect();
}

TEST_F(ComposerTest, SendsNothingWhenTheTargetHasTheWrongSize)
{
    const auto composer = compose();
    ASSERT_TRUE(initialize(*composer));

    // Two values are enough for the first robot, and must not reach it either
    for (const auto& target : {vec({}), vec({1.1, 1.2}), vec({1.1, 1.2, 1.3, 1.4}), vec({1, 2, 3, 4, 5, 6})})
        EXPECT_THROW(composer->set_target_joint_positions(target), std::runtime_error) << target.size() << " values";
    keep_doing([&] { rclcpp::spin_some(robots_node_); }, 300ms);
    EXPECT_FALSE(robot_a_.is_enabled());
    EXPECT_FALSE(robot_b_.is_enabled());
}

TEST_F(ComposerTest, StopsWaitingForTheRobotsAtShutdown)
{
    const auto composer = compose();
    std::atomic_bool returned{false};
    std::thread thread(
        [&]
        {
            composer->initialize();
            returned = true;
        });
    std::this_thread::sleep_for(100ms);
    EXPECT_FALSE(returned);
    signaler_->shutdown();
    EXPECT_TRUE(wait_until([&] { return returned.load(); }));
    thread.join();
}

TEST_F(ComposerTest, TakesTheJointLimitsFromTheRobotFile)
{
    const auto path = std::filesystem::temp_directory_path() / (prefix_ + "_" + std::to_string(getpid()) + ".json");
    std::ofstream(path) << R"({
        "robot_type": "DQ_SerialManipulatorDH",
        "angle_mode": "degree",
        "theta": [0, 0], "d": [0, 0], "a": [1, 1], "alpha": [0, 0], "types": [0, 0],
        "lower_q_limit": [-90, -180], "upper_q_limit": [90, 180],
        "lower_q_dot_limit": [-1, -1], "upper_q_dot_limit": [1, 1],
        "effector": [1, 0, 0, 0, 0, 0, 0, 0],
        "reference_frame": [1, 0, 0, 0, 0, 0, 0, 0]
    })";
    const auto composer = compose(path.string());
    std::filesystem::remove(path);

    // Without waiting for the robots, whose own limits are not used
    const auto [lower, upper] = composer->get_joint_limits();
    EXPECT_TRUE(lower.isApprox(vec({-M_PI_2, -M_PI}), 1e-6)) << lower.transpose();
    EXPECT_TRUE(upper.isApprox(vec({M_PI_2, M_PI}), 1e-6)) << upper.transpose();
}

}  // namespace
