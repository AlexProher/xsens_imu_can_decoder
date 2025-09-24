#pragma once

#include <memory>
#include <array>
#include <utility>


#include "rclcpp/rclcpp.hpp"
#include "rclcpp/parameter.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

#include "sensor_msgs/msg/imu.hpp"
#include "geometry_msgs/msg/vector3.hpp"


class ImuNode : public rclcpp::Node, public std::enable_shared_from_this<ImuNode>
{
public:
    using SharedPtr = std::shared_ptr<ImuNode>;

    static SharedPtr create()
    {
        SharedPtr instance(new ImuNode());
        instance->self_ = instance;
        instance->post_init();  // Now it's safe to use shared_from_this
        return instance;
    }

private:

    ImuNode();
    SharedPtr self_;

    sensor_msgs::msg::Imu imu_msg_;

    void post_init();

    void init_publishers();
    void init_subscribers();
    void init_timers();

    void lin_acc_callback(const geometry_msgs::msg::Vector3::SharedPtr lin_acc_msg);
    void ang_vel_callback(const geometry_msgs::msg::Vector3::SharedPtr ang_vel_msg);
    void timer_callback();

    // Publisher
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;

    // Subsribers
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr sub_lin_acc_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr sub_ang_vel_;

    // Timer
    rclcpp::TimerBase::SharedPtr timer_;

    rclcpp::Time node_start_time_;
    rclcpp::Time init_time_;
};