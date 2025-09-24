#pragma once

#include <memory>
#include <array>
#include <utility>


#include "rclcpp/rclcpp.hpp"
#include "rclcpp/parameter.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/int16.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "can_msgs/msg/frame.hpp"

#include "xsens.h"


class ImuCanInterface : public rclcpp::Node, public std::enable_shared_from_this<ImuCanInterface>
{
public:
    using SharedPtr = std::shared_ptr<ImuCanInterface>;

    /// Factory method to avoid bad_weak_ptr crash
    static SharedPtr create()
    {
        SharedPtr instance(new ImuCanInterface());
        instance->self_ = instance;
        instance->post_init();  // Now it's safe to use shared_from_this
        return instance;
    }

    // Public accessors for diagnostics or external use
    rclcpp::Time get_last_cmd_vel_time() const { return last_cmd_vel_time_; }
    uint32_t get_firmware_version() const { return firmware_version_; }
    uint8_t get_system_errors() const { return system_errors_; }

    rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr get_can_tx_pub() const { return pub_can_tx_; }

private:
    // Constructor is private to enforce use of `create()`
    ImuCanInterface();

    // void timing_check();
    void post_init();  // Called after self_ is valid
    void get_parameters();
    // bool init_can_interface();
    void init_publishers();
    void init_subscribers();
    // void init_timers();

    // void activate_robot();  

    // Callbacks
    // void cmdSendAccel (const uha_zoe_can_msgs::msg::CmdAccel::SharedPtr cmdAccel);
    // void cmdSendBrake (const uha_zoe_can_msgs::msg::CmdBrake::SharedPtr cmdBrake);
    // void cmdSendSteering (const uha_zoe_can_msgs::msg::CmdSteering::SharedPtr cmdSteer);

    void can_rx_callback(const can_msgs::msg::Frame::SharedPtr canMsg);
    // void control_timer_callback();
    rcl_interfaces::msg::SetParametersResult parameter_change_callback(const std::vector<rclcpp::Parameter> &params);

    // Shared pointer to self to avoid bad_weak_ptr
    SharedPtr self_;
    
    // ROS Parameters
    
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
    int control_loop_rate_hz_ ;
    bool callback_parameters_ ;
    bool security_ ;
    bool decode_ ;
    bool encode_ ;

    // Publishers
    rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr pub_can_tx_;
    
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr pub_lin_acc_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr pub_ang_vel_;
    rclcpp::Publisher<geometry_msgs::msg::Quaternion>::SharedPtr pub_quaternion_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr pub_error_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr pub_warn_;
    rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr pub_simpletime_;
    rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr pub_groupcounter_;


    // Subscribers
    rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr sub_can_rx_;
    
    // rclcpp::Subscription<uha_zoe_can_msgs::msg::CmdAccel>::SharedPtr sub_cmd_accel_;


    // Timers
    rclcpp::TimerBase::SharedPtr control_timer_;

    // State
    
    // CAN to Vehicle
    
    rclcpp::Time t_ref_, t_exec_end_;
		
    std_msgs::msg::Header ImuHeader_;

    double linear_x_{0.0};
    double angular_z_{0.0};

    rclcpp::Time last_cmd_vel_time_;
    rclcpp::Time last_brake_command_time_;
    uint32_t firmware_version_{0x010000}; // put the version of the FH ECU firmware
    uint8_t system_errors_{0};

    rclcpp::Time init_time_;

    // Initialization logic
    rclcpp::Time node_start_time_;
    bool initialization_done_ = false;


};