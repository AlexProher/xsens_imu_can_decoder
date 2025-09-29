#include <cstdio>

#include "uha_imu_zoe_can/imu_can_interface.hpp"

using namespace std::chrono_literals;

// constructor
ImuCanInterface::ImuCanInterface() : Node("imu_uha")
{

  node_start_time_ = this->now();
  init_time_ = this->now();

}

void ImuCanInterface::post_init()
{
  // Set this AFTER ROS is fully ready
  init_time_ = this->now();
  
  this->get_parameters();
  this->init_publishers();
  this->init_subscribers();
//   this->init_timers();
  
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = ImuCanInterface::create();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
