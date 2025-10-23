// Copyright 2025 PRETIL, CRIStAL Lab. University of Lille, CNRS
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Authors:
//  - Maxime Duquesne, maxime.duquesne@univ-lille.fr
//  - Gauthier De Smet, gauthier.de-smet@univ-lille.fr
//  - Gerald Dherbomez, gerald.dherbomez@univ-lille.fr

#include <cstdio>

#include "uha_imu_zoe_can/imu_can_interface.hpp"

using namespace std::chrono_literals;

// void ImuCanInterface::init_timers()
// {
//   if(encode_){
//     control_timer_ = this->create_wall_timer(std::chrono::milliseconds((1/control_loop_rate_hz_)), std::bind(&ImuCanInterface::control_timer_callback, this));
//   }
// }

rcl_interfaces::msg::SetParametersResult ImuCanInterface::parameter_change_callback(const std::vector<rclcpp::Parameter> &params)
{
  RCLCPP_INFO(this->get_logger(), "Callback Parameters Call");
  // Create a result object to report the outcome of parameter changes.
  auto result = rcl_interfaces::msg::SetParametersResult();
  // Assume success unless an unsupported parameter is encountered.
  result.successful = true;
  
  for (const auto &param : params) 
  {
    if (param.get_name() == "control_loop_rate_hz")
    {
      control_loop_rate_hz_ = this->get_parameter("control_loop_rate_hz").as_int();
      RCLCPP_INFO(this->get_logger(), "control_loop_rate_hz set to : %i", control_loop_rate_hz_);
    }
    if (param.get_name() == "security")
    {
      this->declare_parameter<bool>("security", true);
      RCLCPP_INFO(this->get_logger(), "security set to : %d", security_);
    }
  }
  return result;
}


void ImuCanInterface::get_parameters()
{
  // declare parameters
  this->declare_parameter<int>("control_loop_rate_hz", 100); // default to 100 Hz
  this->declare_parameter<bool>("callback_parameters", true); // enable parameters callback
  this->declare_parameter<bool>("security", true); // default to 100 Hz
  this->declare_parameter<bool>("decode", true); // enable can decode
  this->declare_parameter<bool>("encode", true); // enable can encode
  
  // get parameters
  control_loop_rate_hz_ = this->get_parameter("control_loop_rate_hz").as_int();
  callback_parameters_ = this->get_parameter("callback_parameters").as_bool();
  security_ = this->get_parameter("security").as_bool();
  decode_ = this->get_parameter("decode").as_bool();
  encode_ = this->get_parameter("encode").as_bool();
  
  if(callback_parameters_){
    // callback for parameters
    parameter_callback_handle_ = this->add_on_set_parameters_callback(std::bind(&ImuCanInterface::parameter_change_callback, this, std::placeholders::_1));      
  }
  
}

void ImuCanInterface::init_publishers()
{
  if(encode_){
    pub_can_tx_ = this->create_publisher<can_msgs::msg::Frame>("/imu/can_rx", 100);
  }
  if(decode_){
    pub_error_ = this->create_publisher<std_msgs::msg::Int8>("/imu/error", 100);
    pub_warn_ = this->create_publisher<std_msgs::msg::Int8>("/imu/warning", 100);
    pub_simpletime_ = this->create_publisher<std_msgs::msg::Header>("/imu/simpletime", 100);
    pub_groupcounter_ = this->create_publisher<std_msgs::msg::Int16>("/imu/groupcounter", 100);
    pub_statusword_ = this->create_publisher<uha_imu_zoe_can_msgs::msg::StatusWord>("/imu/statusword", 100);
    pub_quaternion_ = this->create_publisher<geometry_msgs::msg::Quaternion>("/imu/orientation", 100);
    pub_deltav_ = this->create_publisher<uha_imu_zoe_can_msgs::msg::DeltaV>("/imu/deltav", 100);
    pub_rate_turn_ = this->create_publisher<geometry_msgs::msg::Vector3>("/imu/rate_turn", 100);
    pub_deltaq_ = this->create_publisher<uha_imu_zoe_can_msgs::msg::DeltaQ>("/imu/deltaq", 100);
    pub_lin_acc_ = this->create_publisher<geometry_msgs::msg::Vector3>("/imu/lin_acceleration", 100);
    pub_hr_acc_ = this->create_publisher<geometry_msgs::msg::Vector3>("/imu/hr_acceleration", 100);
    pub_free_acc_ = this->create_publisher<geometry_msgs::msg::Vector3>("/imu/free_acceleration", 100);
    pub_rate_turn_hr_ = this->create_publisher<geometry_msgs::msg::Vector3>("/imu/rate_turnhr", 100);
    pub_mag_field_ = this->create_publisher<geometry_msgs::msg::Vector3>("/imu/magnetic_field", 100);
    pub_temperature_ = this->create_publisher<std_msgs::msg::Int16>("/imu/temperature", 100);
    pub_pressure_ = this->create_publisher<std_msgs::msg::Int32>("/imu/pressure", 100);
    pub_utc_ = this->create_publisher<uha_imu_zoe_can_msgs::msg::Utc>("/imu/utc", 100);
    pub_euler_angles_ = this->create_publisher<uha_imu_zoe_can_msgs::msg::EulerAngles>("/imu/euler_angles", 100);
    pub_lat_lon_ = this->create_publisher<uha_imu_zoe_can_msgs::msg::LatLon>("/imu/lat_lon", 100);
    pub_alt_elipsoid_ = this->create_publisher<std_msgs::msg::Int32>("/imu/altitude_elipsoid", 100);
    
    pub_position_ecef_x_ = this->create_publisher<std_msgs::msg::Int32>("/imu/position_ecef_x", 100);
    pub_position_ecef_y_ = this->create_publisher<std_msgs::msg::Int32>("/imu/position_ecef_y", 100);
    pub_position_ecef_z_ = this->create_publisher<std_msgs::msg::Int32>("/imu/position_ecef_z", 100);
    
    pub_velocity_ = this->create_publisher<geometry_msgs::msg::Vector3>("/imu/velocity", 100);
    
    pub_gnss_receiver_status_ = this->create_publisher<uha_imu_zoe_can_msgs::msg::GnssReceiverStatus>("/imu/gnss_status", 100);
    pub_gnss_receiver_dop_ = this->create_publisher<uha_imu_zoe_can_msgs::msg::GnssReceiverDop>("/imu/gnss_dop", 100);
  }
}

void ImuCanInterface::init_subscribers()
{
//   if(encode_){
//     sub_cmd_accel_ = this->create_subscription<uha_zoe_can_msgs::msg::CmdAccel>("/cmd_accel", rclcpp::SensorDataQoS(),std::bind(&VehicleCanInterface::cmdSendAccel, this, std::placeholders::_1));
//     sub_cmd_brake_ = this->create_subscription<uha_zoe_can_msgs::msg::CmdBrake>("/cmd_brake", rclcpp::SensorDataQoS(),std::bind(&VehicleCanInterface::cmdSendBrake, this, std::placeholders::_1));
//     sub_cmd_steering_ = this->create_subscription<uha_zoe_can_msgs::msg::CmdSteering>("/cmd_steering", rclcpp::SensorDataQoS(),std::bind(&VehicleCanInterface::cmdSendSteering, this, std::placeholders::_1));
//   }
  if(decode_){
    sub_can_rx_ = this->create_subscription<can_msgs::msg::Frame>("/imu/can_tx", rclcpp::SensorDataQoS(),std::bind(&ImuCanInterface::can_rx_callback, this, std::placeholders::_1));
  }
}
