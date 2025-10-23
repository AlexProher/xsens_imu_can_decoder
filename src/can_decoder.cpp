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
        // ---------------------------------  CAN ID 0x05u - SIMPLETIME ---------------------------------
        case XSENS_SAMPLE_TIME_FRAME_ID: {
            xsens_sample_time_t canMsgTime;
            // Message decoding
            error = xsens_sample_time_unpack(&canMsgTime, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                auto simpletime_msg = std_msgs::msg::Header();
                simpletime_msg.stamp.sec = xsens_sample_time_timestamp_decode(canMsgTime.timestamp);
                simpletime_msg.stamp.nanosec = simpletime_msg.stamp.sec*1e9; //TODO probably wrong
                simpletime_msg.frame_id = "imu";
                pub_simpletime_->publish(simpletime_msg);
            }
            break;
        }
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
        // ---------------------------------  CAN ID 0x11u - STATUS_WORLD ---------------------------------
        case XSENS_STATUS_WORD_FRAME_ID: {
            xsens_status_word_t canMsgStatusWord;
            // Message decoding
            error = xsens_status_word_unpack(&canMsgStatusWord, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                // Currently no publication for this CAN message
                auto status_word_msg = uha_imu_zoe_can_msgs::msg::StatusWord();
                status_word_msg.have_gnss_time_pulse = xsens_status_word_have_gnss_time_pulse_decode(canMsgStatusWord.have_gnss_time_pulse);
                status_word_msg.rtk_status = xsens_status_word_rtk_status_decode(canMsgStatusWord.rtk_status);
                status_word_msg.filter_mode = xsens_status_word_filter_mode_decode(canMsgStatusWord.filter_mode);
                status_word_msg.retransmitted = xsens_status_word_retransmitted_decode(canMsgStatusWord.retransmitted);
                status_word_msg.clipping_detected = xsens_status_word_clipping_detected_decode(canMsgStatusWord.clipping_detected);
                status_word_msg.interpolated = xsens_status_word_interpolated_decode(canMsgStatusWord.interpolated);
                status_word_msg.sync_in = xsens_status_word_sync_in_decode(canMsgStatusWord.sync_in);
                status_word_msg.sync_out = xsens_status_word_sync_out_decode(canMsgStatusWord.sync_out);
                status_word_msg.clip_acc_x = xsens_status_word_clip_acc_x_decode(canMsgStatusWord.clip_acc_x);
                status_word_msg.clip_acc_y = xsens_status_word_clip_acc_y_decode(canMsgStatusWord.clip_acc_y);
                status_word_msg.clip_acc_z = xsens_status_word_clip_acc_z_decode(canMsgStatusWord.clip_acc_z);
                status_word_msg.clip_gyr_x = xsens_status_word_clip_gyr_x_decode(canMsgStatusWord.clip_gyr_x);
                status_word_msg.clip_gyr_y = xsens_status_word_clip_gyr_y_decode(canMsgStatusWord.clip_gyr_y);
                status_word_msg.clip_gyr_z = xsens_status_word_clip_gyr_z_decode(canMsgStatusWord.clip_gyr_z);
                status_word_msg.clip_mag_x = xsens_status_word_clip_mag_x_decode(canMsgStatusWord.clip_mag_x);
                status_word_msg.clip_mag_y = xsens_status_word_clip_mag_y_decode(canMsgStatusWord.clip_mag_y);
                status_word_msg.clip_mag_z = xsens_status_word_clip_mag_z_decode(canMsgStatusWord.clip_mag_z);
                status_word_msg.self_test_ok = xsens_status_word_self_test_ok_decode(canMsgStatusWord.self_test_ok);
                status_word_msg.orientation_valid = xsens_status_word_orientation_valid_decode(canMsgStatusWord.orientation_valid);
                status_word_msg.gps_valid = xsens_status_word_gps_valid_decode(canMsgStatusWord.gps_valid);
                status_word_msg.no_rotation = xsens_status_word_no_rotation_decode(canMsgStatusWord.no_rotation);
                status_word_msg.representative_motion = xsens_status_word_representative_motion_decode(canMsgStatusWord.representative_motion);
                status_word_msg.external_clock_synced = xsens_status_word_external_clock_synced_decode(canMsgStatusWord.external_clock_synced);

                pub_statusword_->publish(status_word_msg);
            }
            break;
        }

        // ---------------------------------  CAN ID 0x21u - QUATERNION   ---------------------------------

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

        // ---------------------------------    CAN ID 0x31u - DELTA V    ---------------------------------
        
        case XSENS_DELTA_V_FRAME_ID: {
            xsens_delta_v_t canMsgDeltaV;
            // Message decoding
            error = xsens_delta_v_unpack(&canMsgDeltaV, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                auto delta_v_msg = uha_imu_zoe_can_msgs::msg::DeltaV();
                delta_v_msg.x = xsens_delta_v_x_decode(canMsgDeltaV.x);
                delta_v_msg.y= xsens_delta_v_x_decode(canMsgDeltaV.y);
                delta_v_msg.z = xsens_delta_v_x_decode(canMsgDeltaV.z);
                delta_v_msg.exp = xsens_delta_v_x_decode(canMsgDeltaV.exponent);
                pub_deltav_->publish(delta_v_msg);
            }
            break;
        }
        
        // ---------------------------------  CAN ID 0x32u - RATE_OF_TURN ---------------------------------
        case XSENS_RATE_OF_TURN_FRAME_ID: {
            xsens_rate_of_turn_t canMsgRateOfTurn;
            // Message decoding
            error = xsens_rate_of_turn_unpack(&canMsgRateOfTurn, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                geometry_msgs::msg::Vector3 rate_turn_msg;
                rate_turn_msg.x = xsens_rate_of_turn_gyr_x_decode(canMsgRateOfTurn.gyr_x);
                rate_turn_msg.y = xsens_rate_of_turn_gyr_y_decode(canMsgRateOfTurn.gyr_y);
                rate_turn_msg.z = xsens_rate_of_turn_gyr_z_decode(canMsgRateOfTurn.gyr_z);
                
                pub_rate_turn_->publish(rate_turn_msg);
            }
            break;
        }     

        // ---------------------------------    CAN ID 0x33u - DELTA Q    ---------------------------------

        case XSENS_DELTA_Q_FRAME_ID: {
            xsens_delta_q_t canMsgDeltaQ;
            // Message decoding
            error = xsens_delta_q_unpack(&canMsgDeltaQ, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                auto delta_q_msg = uha_imu_zoe_can_msgs::msg::DeltaQ();
                delta_q_msg.q1 = xsens_delta_q_delta_q1_decode(canMsgDeltaQ.delta_q1);
                delta_q_msg.q2= xsens_delta_q_delta_q2_decode(canMsgDeltaQ.delta_q2);
                delta_q_msg.q3 = xsens_delta_q_delta_q3_decode(canMsgDeltaQ.delta_q3);
                delta_q_msg.q4 = xsens_delta_q_delta_q4_decode(canMsgDeltaQ.delta_q4);
                pub_deltaq_->publish(delta_q_msg);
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
                linear_accel_msg.x = xsens_acceleration_acc_x_decode(canMsgAccel.acc_x);
                linear_accel_msg.y = xsens_acceleration_acc_y_decode(canMsgAccel.acc_y);
                linear_accel_msg.z = xsens_acceleration_acc_z_decode(canMsgAccel.acc_z);
                
                pub_lin_acc_->publish(linear_accel_msg);
            }
            break;
        }
        
        // ---------------------------------  CAN ID 0x35u - FREE ACCELERATION ---------------------------------
        case XSENS_FREE_ACCELERATION_FRAME_ID: {
            xsens_free_acceleration_t canMsgFreeAccel;
            // Message decoding
            error = xsens_free_acceleration_unpack(&canMsgFreeAccel, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                geometry_msgs::msg::Vector3 free_accel_msg;
                free_accel_msg.x = xsens_acceleration_acc_x_decode(canMsgFreeAccel.free_acc_x);
                free_accel_msg.y = xsens_acceleration_acc_y_decode(canMsgFreeAccel.free_acc_y);
                free_accel_msg.z = xsens_acceleration_acc_z_decode(canMsgFreeAccel.free_acc_z);
                
                pub_free_acc_->publish(free_accel_msg);
            }
            break;
        }
        
        // ---------------------------------  CAN ID 0x61u - RATE_OF_TURN_HR ---------------------------------
        case XSENS_RATE_OF_TURN_HR_FRAME_ID: {
            xsens_rate_of_turn_hr_t canMsgRateOfTurnHr;
            // Message decoding
            error = xsens_rate_of_turn_hr_unpack(&canMsgRateOfTurnHr, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                geometry_msgs::msg::Vector3 rate_turn_hr_msg;
                // msgConditionActivation.header = canMsg->header;
                rate_turn_hr_msg.x = xsens_rate_of_turn_hr_hr_gyr_x_decode(canMsgRateOfTurnHr.hr_gyr_x);
                rate_turn_hr_msg.y = xsens_rate_of_turn_hr_hr_gyr_y_decode(canMsgRateOfTurnHr.hr_gyr_y);
                rate_turn_hr_msg.z = xsens_rate_of_turn_hr_hr_gyr_z_decode(canMsgRateOfTurnHr.hr_gyr_z);
                
                pub_rate_turn_hr_->publish(rate_turn_hr_msg);
            }
            break;
        }     

        // ---------------------------------  CAN ID 0x62u - ACCELERATION_HR ---------------------------------
        case XSENS_ACCELERATION_HR_FRAME_ID: {
            xsens_acceleration_hr_t canMsgAccelHr;
            // Message decoding
            error = xsens_acceleration_hr_unpack(&canMsgAccelHr, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                geometry_msgs::msg::Vector3 hr_accel_msg;
                hr_accel_msg.x = xsens_acceleration_hr_hr_acc_x_decode(canMsgAccelHr.hr_acc_x);
                hr_accel_msg.y = xsens_acceleration_hr_hr_acc_y_decode(canMsgAccelHr.hr_acc_y);
                hr_accel_msg.z = xsens_acceleration_hr_hr_acc_z_decode(canMsgAccelHr.hr_acc_z);
                
                pub_hr_acc_->publish(hr_accel_msg);
            }
            break;
        }

        // ---------------------------------  CAN ID 0x41u - MAGNETIC_FIELD ---------------------------------
        case XSENS_MAGNETIC_FIELD_FRAME_ID: {
            xsens_magnetic_field_t canMsgMagField;
            // Message decoding
            error = xsens_magnetic_field_unpack(&canMsgMagField, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                geometry_msgs::msg::Vector3 mag_field_msg;
                mag_field_msg.x = xsens_magnetic_field_mag_x_decode(canMsgMagField.mag_x);
                mag_field_msg.y = xsens_magnetic_field_mag_y_decode(canMsgMagField.mag_y);
                mag_field_msg.z = xsens_magnetic_field_mag_z_decode(canMsgMagField.mag_z);
                
                pub_mag_field_->publish(mag_field_msg);
            }
            break;
        }
        
        // ---------------------------------  CAN ID 0x51u - TEMPERATURE ---------------------------------
        case XSENS_TEMPERATURE_FRAME_ID: {
            xsens_temperature_t canMsgTemperature;
            // Message decoding
            error = xsens_temperature_unpack(&canMsgTemperature, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                auto temperature_msg = std_msgs::msg::Int16();
                temperature_msg.data = canMsgTemperature.temperature;
                pub_temperature_->publish(temperature_msg);
            }
            break;
        }

        // ---------------------------------  CAN ID 0x52u - BAROMETRIC_PRESSURE ---------------------------------
        case XSENS_BAROMETRIC_PRESSURE_FRAME_ID: {
            xsens_barometric_pressure_t canMsgPressure;
            // Message decoding
            error = xsens_barometric_pressure_unpack(&canMsgPressure, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                auto pressure_msg = std_msgs::msg::Int32();
                pressure_msg.data = canMsgPressure.pressure;
                pub_pressure_->publish(pressure_msg);
            }
            break;
        }

        // ---------------------------------  CAN ID 0x07u - UTC ---------------------------------
        case XSENS_UTC_FRAME_ID: {
            xsens_utc_t canMsgUTC;
            // Message decoding
            error = xsens_utc_unpack(&canMsgUTC, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                auto utc_msg = uha_imu_zoe_can_msgs::msg::Utc();
                utc_msg.year = xsens_utc_year_decode(canMsgUTC.year);
                utc_msg.month = xsens_utc_month_decode(canMsgUTC.month);
                utc_msg.day = xsens_utc_day_decode(canMsgUTC.day);
                utc_msg.hour = xsens_utc_hour_decode(canMsgUTC.hour);
                utc_msg.minute = xsens_utc_minute_decode(canMsgUTC.minute);
                utc_msg.second = xsens_utc_second_decode(canMsgUTC.second);
                utc_msg.tenthms = xsens_utc_tenthms_decode(canMsgUTC.tenthms);
                pub_utc_->publish(utc_msg);
            }
            break;
        }
        // ---------------------------------  CAN ID 0x22u - EULER_ANGLES ---------------------------------
        case XSENS_EULER_ANGLES_FRAME_ID: {
            xsens_euler_angles_t canMsgEulerAngles;
            // Message decoding
            error = xsens_euler_angles_unpack(&canMsgEulerAngles, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                auto euler_angles_msg = uha_imu_zoe_can_msgs::msg::EulerAngles();
                euler_angles_msg.roll = xsens_euler_angles_roll_decode(canMsgEulerAngles.roll);
                euler_angles_msg.pitch = xsens_euler_angles_pitch_decode(canMsgEulerAngles.pitch);
                euler_angles_msg.yaw = xsens_euler_angles_yaw_decode(canMsgEulerAngles.yaw);
                pub_euler_angles_->publish(euler_angles_msg);
            }
            break;
        }

        // ---------------------------------  CAN ID 0x71u - LAT_LON ---------------------------------
        case XSENS_LAT_LON_FRAME_ID: {
            xsens_lat_lon_t canMsgLatLon;
            // Message decoding
            error = xsens_lat_lon_unpack(&canMsgLatLon, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                auto lat_lon_msg = uha_imu_zoe_can_msgs::msg::LatLon();
                lat_lon_msg.lat = xsens_lat_lon_latitude_decode(canMsgLatLon.latitude);
                lat_lon_msg.lon = xsens_lat_lon_longitude_decode(canMsgLatLon.longitude);
                pub_lat_lon_->publish(lat_lon_msg);
            }
            break;
        }
        // ---------------------------------  CAN ID 0x72u - ALTITUDE ---------------------------------
        case XSENS_ALTITUDE_ELLIPSOID_FRAME_ID: {
            xsens_altitude_ellipsoid_t canMsgAlt;
            // Message decoding
            error = xsens_altitude_ellipsoid_unpack(&canMsgAlt, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                auto alt_msg = std_msgs::msg::Int32();
                alt_msg.data = xsens_altitude_ellipsoid_alt_ellipsoid_decode(canMsgAlt.alt_ellipsoid);
                pub_alt_elipsoid_->publish(alt_msg);
            }
            break;
        }

        // ---------------------------------  CAN ID 0x73u - POSITION_ECEF_X ---------------------------------
        case XSENS_POSITION_ECEF_X_FRAME_ID: {
            xsens_position_ecef_x_t canMsgEcefX;
            // Message decoding
            error = xsens_position_ecef_x_unpack(&canMsgEcefX, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                auto ecef_x_msg = std_msgs::msg::Int32();
                ecef_x_msg.data = xsens_position_ecef_x_position_ecef_x_decode(canMsgEcefX.position_ecef_x);
                pub_position_ecef_x_->publish(ecef_x_msg);
            }
            break;
        }

        // ---------------------------------  CAN ID 0x73u - POSITION_ECEF_Y ---------------------------------
        case XSENS_POSITION_ECEF_Y_FRAME_ID: {
            xsens_position_ecef_y_t canMsgEcefY;
            // Message decoding
            error = xsens_position_ecef_y_unpack(&canMsgEcefY, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                auto ecef_y_msg = std_msgs::msg::Int32();
                ecef_y_msg.data = xsens_position_ecef_y_position_ecef_y_decode(canMsgEcefY.position_ecef_y);
                pub_position_ecef_y_->publish(ecef_y_msg);
            }
            break;
        }

        // ---------------------------------  CAN ID 0x73u - POSITION_ECEF_Z ---------------------------------
        case XSENS_POSITION_ECEF_Z_FRAME_ID: {
            xsens_position_ecef_z_t canMsgEcefZ;
            // Message decoding
            error = xsens_position_ecef_z_unpack(&canMsgEcefZ, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                auto ecef_z_msg = std_msgs::msg::Int32();
                ecef_z_msg.data = xsens_position_ecef_z_position_ecef_z_decode(canMsgEcefZ.position_ecef_z);
                pub_position_ecef_z_->publish(ecef_z_msg);
            }
            break;
        }

        // ---------------------------------  CAN ID 0x76u - MAGNETIC_FIELD ---------------------------------
        case XSENS_VELOCITY_FRAME_ID: {
            xsens_velocity_t canMsgVelocity;
            // Message decoding
            error = xsens_velocity_unpack(&canMsgVelocity, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                geometry_msgs::msg::Vector3 velocity_msg;
                velocity_msg.x = xsens_velocity_vel_x_decode(canMsgVelocity.vel_x);
                velocity_msg.y = xsens_velocity_vel_y_decode(canMsgVelocity.vel_y);
                velocity_msg.z = xsens_velocity_vel_z_decode(canMsgVelocity.vel_z);
                
                pub_velocity_->publish(velocity_msg);
            }
            break;
        }

        // ---------------------------------  CAN ID 0x79u - XSENS_GNSS_RECEIVER_STATUS ---------------------------------
        case XSENS_GNSS_RECEIVER_STATUS_FRAME_ID: {
            xsens_gnss_receiver_status_t canMsgGnssStatus;
            // Message decoding
            error = xsens_gnss_receiver_status_unpack(&canMsgGnssStatus, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                auto gnss_status_msg = uha_imu_zoe_can_msgs::msg::GnssReceiverStatus();
                gnss_status_msg.fix_type = xsens_gnss_receiver_status_fix_type_decode(canMsgGnssStatus.fix_type);
                gnss_status_msg.num_sv = xsens_gnss_receiver_status_num_sv_decode(canMsgGnssStatus.num_sv);
                gnss_status_msg.flags = xsens_gnss_receiver_status_flags_decode(canMsgGnssStatus.flags);
                gnss_status_msg.valid = xsens_gnss_receiver_status_valid_decode(canMsgGnssStatus.valid);
                gnss_status_msg.num_svs = xsens_gnss_receiver_status_num_svs_decode(canMsgGnssStatus.num_svs);

                pub_gnss_receiver_status_->publish(gnss_status_msg);
            }
            break;
        }

                // ---------------------------------  CAN ID 0x7au - XSENS_GNSS_RECEIVER_DOP ---------------------------------
        case XSENS_GNSS_RECEIVER_DOP_FRAME_ID: {
            xsens_gnss_receiver_dop_t canMsgGnssDop;
            // Message decoding
            error = xsens_gnss_receiver_dop_unpack(&canMsgGnssDop, canData, (size_t)canMsg->dlc);
            // If the decoding is done correctly, the ROS message is completed and published
            if(error >= 0){
                auto gnss_dop_msg = uha_imu_zoe_can_msgs::msg::GnssReceiverDop();
                gnss_dop_msg.pdop = xsens_gnss_receiver_dop_pdop_decode(canMsgGnssDop.pdop);
                gnss_dop_msg.tdop = xsens_gnss_receiver_dop_tdop_decode(canMsgGnssDop.tdop);
                gnss_dop_msg.vdop = xsens_gnss_receiver_dop_vdop_decode(canMsgGnssDop.vdop);
                gnss_dop_msg.hdop = xsens_gnss_receiver_dop_hdop_decode(canMsgGnssDop.hdop);

                pub_gnss_receiver_dop_->publish(gnss_dop_msg);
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