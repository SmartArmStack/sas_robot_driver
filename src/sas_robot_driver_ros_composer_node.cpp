/*
# Copyright (c) 2016-2025 Murilo Marques Marinho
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
#
# ################################################################
#
#   Author: Murilo M. Marinho, email: murilomarinodeo@ieee.org
#
# ################################################################*/
#include <exception>
#include <rclcpp/rclcpp.hpp>
#include <sas_common/sas_common.hpp>
#include "sas_robot_driver_ros_composer.hpp"
#include <sas_robot_driver/sas_robot_driver_ros.hpp>

/*********************************************
 * SIGNAL HANDLER
 * *******************************************/
#include <csignal>
// The signal handler can only reach a global variable.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
static std::atomic_bool kill_this_process(false);
void sig_int_handler(int)
{
    kill_this_process = true;
}

int main(int argc, char** argv)
{
    if (signal(SIGINT, sig_int_handler) == SIG_ERR)
    {
        throw std::runtime_error("::Error setting the signal int handler.");
    }

    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    auto node = std::make_shared<rclcpp::Node>("sas_robot_driver_ros_composer_node");

    try
    {
        RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Loading parameters from parameter server.");
        sas::RobotDriverROSComposerConfiguration robot_driver_ros_composer_configuration;

        sas::get_ros_parameter(node, "robot_driver_client_names",
                               robot_driver_ros_composer_configuration.robot_driver_client_names);

        sas::get_ros_parameter(node, "override_joint_limits_with_robot_parameter_file",
                               robot_driver_ros_composer_configuration.override_joint_limits_with_robot_parameter_file);
        if (robot_driver_ros_composer_configuration.override_joint_limits_with_robot_parameter_file)
        {
            sas::get_ros_parameter(node, "robot_parameter_file_path",
                                   robot_driver_ros_composer_configuration.robot_parameter_file_path);
            RCLCPP_INFO_STREAM_ONCE(
                node->get_logger(),
                "::Overriding joint limits with " + robot_driver_ros_composer_configuration.robot_parameter_file_path);
        }
        else
            RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Concatenating the joint limits from each robot.");

        sas::RobotDriverROSConfiguration robot_driver_ros_configuration;
        sas::get_ros_parameter(node, "thread_sampling_time_sec",
                               robot_driver_ros_configuration.thread_sampling_time_sec);

        robot_driver_ros_configuration.robot_driver_provider_prefix = node->get_name();
        RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Parameters OK.");

        RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Instantiating RobotDriverROSComposer.");
        auto shutdown_signaler = std::make_shared<marinholab::sas::core::ShutdownSignaler>(&kill_this_process);
        auto robot_driver_composer = std::make_shared<sas::RobotDriverROSComposer>(
            robot_driver_ros_composer_configuration, node, shutdown_signaler);
        RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Instantiating RobotDriverROS.");

        sas::RobotDriverROS robot_driver_ros(
            node, robot_driver_composer, robot_driver_ros_configuration,
            std::make_shared<marinholab::sas::core::ShutdownSignaler>(&kill_this_process));
        robot_driver_ros.control_loop();
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR_STREAM_ONCE(node->get_logger(), std::string("::Exception::") + e.what());
    }

    return 0;
}
