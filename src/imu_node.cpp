#include <cstdio>

#include "uha_imu_zoe_can/imu_node.hpp"

using namespace std::chrono_literals;

// constructor
ImuNode::ImuNode() : Node("imu")
{

  node_start_time_ = this->now();

}

void ImuNode::post_init()
{
  // Set this AFTER ROS is fully ready
  init_time_ = this->now();
  
  this->init_publishers();
  this->init_subscribers();
  this->init_timers();
  
}

void ImuNode::init_publishers()
{
    pub_imu_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu", 100);
}

void ImuNode::init_subscribers()
{
    sub_lin_acc_ = this->create_subscription<geometry_msgs::msg::Vector3>("/imu/lin_acceleration", rclcpp::SensorDataQoS(), std::bind(&ImuNode::lin_acc_callback, this, std::placeholders::_1));
    sub_ang_vel_ = this->create_subscription<geometry_msgs::msg::Vector3>("/imu/ang_velocity", rclcpp::SensorDataQoS(), std::bind(&ImuNode::ang_vel_callback, this, std::placeholders::_1));
    
}

void ImuNode::init_timers()
{
    timer_ = this->create_wall_timer(100ms, std::bind(&ImuNode::timer_callback, this));
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = ImuNode::create();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
