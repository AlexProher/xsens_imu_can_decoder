#include <cstdio>

#include "uha_imu_zoe_can/imu_node.hpp"

using namespace std::chrono_literals;

void ImuNode::lin_acc_callback(const geometry_msgs::msg::Vector3::SharedPtr lin_acc_msg)
{
    imu_msg_.linear_acceleration.x = lin_acc_msg->x;
    imu_msg_.linear_acceleration.y = lin_acc_msg->y;
    imu_msg_.linear_acceleration.z = lin_acc_msg->z;

}

void ImuNode::ang_vel_callback(const geometry_msgs::msg::Vector3::SharedPtr ang_vel_msg)
{
    imu_msg_.angular_velocity.x = ang_vel_msg->x;
    imu_msg_.angular_velocity.y = ang_vel_msg->y;
    imu_msg_.angular_velocity.z = ang_vel_msg->z;
}

void ImuNode::timer_callback()
{
    // write a header
    auto header = std_msgs::msg::Header();
    header.stamp = this->now();
    imu_msg_.header = header;
    pub_imu_->publish(imu_msg_);
}