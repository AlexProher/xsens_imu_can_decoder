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

void ImuCanInterface::can_rx_callback(const can_msgs::msg::Frame::SharedPtr canMsg)
{
    try
  {
    // Decode CAN frame comming from the Zoe
    // Decoding error initialization
    int error = 100;

    uint8_t canData[canMsg->data.size()];
    for(int i = 0; i < canMsg->data.size(); i++){
      canData[i] = (std::uint8_t)canMsg->data[i];
    }
  

    // Depanding on the CAN message Id, very big switch
    switch(canMsg->id){
        // ----------------------------- Start Switch CAN ID Case ----------------------------------------------- 
        
        // ---------------------------------  CAN ID 0x01u - ERROR ---------------------------------
        case XSENS_ERROR_FRAME_ID: {
            xsens_error_t canMsgError;
            // Message decoding
            error = xsens_error_unpack(&canMsgError, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                auto error_msg = std_msgs::msg::Int8();
                error_msg.data = canMsgError.dummy; 
                pub_error_->publish(error_msg);
            }
            break;
        }
        // ---------------------------------  CAN ID 0x02u - WARNING ---------------------------------
        case XSENS_WARNING_FRAME_ID: {
            xsens_warning_t canMsgWarn;
            // Message decoding
            error = xsens_warning_unpack(&canMsgWarn, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                auto warn_msg = std_msgs::msg::Int8();
                warn_msg.data = canMsgWarn.warning_code;
                pub_warn_->publish(warn_msg);
            }
            break;
        }
        // // ---------------------------------  CAN ID 0x05u - SIMPLETIME ---------------------------------
        // case XSENS_SAMPLE_TIME_FRAME_ID: {
        //     xsens_sample_time_t canMsgTime;
        //     // Message decoding
        //     error = xsens_sample_time_unpack(&canMsgTime, canData, (size_t)canMsg->dlc);
        //     // If the decoding is done correctly, the ROS message is completed and published
        //     if(error >= 0){
        //         std_msgs::msg::Header simpletime_msg;
        //         simpletime_msg.seq = canMsgTime.timestamp
        //         simpletime_msg.stamp.secs = xsens_sample_time_timestamp_decode(canMsgTime.timestamp);
        //         simpletime_msg.stamp.nsecs = simpletime_msg.stamp.secs*1e9; //TODO probably wrong
        //         simpletime_msg.frame_id = "imu";
        //         pub_simpletime_->publish(simpletime_msg);
        //     }
        //     break;
        // }
        // ---------------------------------  CAN ID 0x06u - GROUPCOUNTER ---------------------------------
        case XSENS_GROUP_COUNTER_FRAME_ID: {
            xsens_group_counter_t canMsgGroupCounter;
            // Message decoding
            error = xsens_group_counter_unpack(&canMsgGroupCounter, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                auto groupcounter_msg = std_msgs::msg::Int16();
                groupcounter_msg.data = canMsgGroupCounter.counter;
                pub_groupcounter_->publish(groupcounter_msg);
            }
            break;
        }
        // ---------------------------------  CAN ID 0x34u - ACCELERATION ---------------------------------
        case XSENS_ACCELERATION_FRAME_ID: {
            xsens_acceleration_t canMsgAccel;
            // Message decoding
            error = xsens_acceleration_unpack(&canMsgAccel, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                geometry_msgs::msg::Vector3 linear_accel_msg;
                // msgConditionActivation.header = canMsg->header;
                linear_accel_msg.x = xsens_acceleration_acc_x_decode(canMsgAccel.acc_x);
                linear_accel_msg.y = xsens_acceleration_acc_y_decode(canMsgAccel.acc_y);
                linear_accel_msg.z = xsens_acceleration_acc_z_decode(canMsgAccel.acc_z);
                
                pub_lin_acc_->publish(linear_accel_msg);
            }
            break;
        }
        // ---------------------------------  CAN ID 0x32u - RATE_OF_TURN ---------------------------------
        case XSENS_RATE_OF_TURN_FRAME_ID: {
            xsens_rate_of_turn_t canMsgAngVel;
            // Message decoding
            error = xsens_rate_of_turn_unpack(&canMsgAngVel, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                geometry_msgs::msg::Vector3 ang_vel_msg;
                // msgConditionActivation.header = canMsg->header;
                ang_vel_msg.x = xsens_rate_of_turn_gyr_x_decode(canMsgAngVel.gyr_x);
                ang_vel_msg.y = xsens_rate_of_turn_gyr_y_decode(canMsgAngVel.gyr_y);
                ang_vel_msg.z = xsens_rate_of_turn_gyr_z_decode(canMsgAngVel.gyr_z);
          
                pub_ang_vel_->publish(ang_vel_msg);
            }
            break;
        }
        // ---------------------------------  CAN ID 0x21u - QUATERNION ---------------------------------
        case XSENS_QUATERNION_FRAME_ID: {
            xsens_quaternion_t canMsgQuat;
            // Message decoding
            error = xsens_quaternion_unpack(&canMsgQuat, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                geometry_msgs::msg::Quaternion quat_msg;
                // msgConditionActivation.header = canMsg->header;
                quat_msg.x = xsens_quaternion_q0_decode(canMsgQuat.q0);
                quat_msg.y = xsens_quaternion_q1_decode(canMsgQuat.q1);
                quat_msg.z = xsens_quaternion_q2_decode(canMsgQuat.q2);
                quat_msg.w = xsens_quaternion_q3_decode(canMsgQuat.q3);
          
                pub_quaternion_->publish(quat_msg);
            }
            break;
        }
        
        
            // --------------------------------- CAN ID ? - Default ---------------------------------
        default:
            // If the CAN message is not in any cases of the switch
            if(error == 100){
                RCLCPP_DEBUG(this->get_logger(), "CAN ID 0x%X not supported for decoding!", canMsg->id);
            }
            // Return the decoding error if an error occur
            else if(error < 0){
                RCLCPP_ERROR(this->get_logger(), "Error %d during CAN ID 0x%X decoding!", error, canMsg->id);
            }
            break;

            
          // ---------------------------------------------------------------- End Switch CAN ID Case ----------------------------------------------------------------          
       
      if(error){
          // If the CAN message is not in any cases of the switch
          if(error == 100){
              //RCLCPP_DEBUG("CAN ID not supported for decoding!\n");
          }
         // Return the decoding error if an error occur
          else{
              //RCLCPP_ERROR("Error '" << error << "' during CAN decoding!\n");
          }
      }
    }
  }
  catch (const std::exception &e)
  {
    RCLCPP_ERROR(this->get_logger(), "CAN decoding error: %s", e.what());
  }
}