//
// Created by Noah on 2024-08-18.
//

#ifndef ARM_FIRMWARE_JOYSTICK_TELEOP_NODE_HPP
#define ARM_FIRMWARE_JOYSTICK_TELEOP_NODE_HPP

#include <string>
#include <unordered_map>
#include <tuple>
#include <chrono>

#include <boost/variant.hpp>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "control_msgs/control_msgs/msg/joint_jog.hpp"

using rcl_interfaces::msg::ParameterType;

class JoystickTeleopNode : public rclcpp::Node {
    // This struct is used because rclcpp does some crazy stuff with templates and we can't use their struct directly.
    typedef struct { std::string name; uint8_t type; std::string description;} ParameterDeclarationStruct;
public:
    static inline const std::vector<ParameterDeclarationStruct> DEFAULT_PARAMETERS = {
        {.name = "global_buttons.deadman_button",              .type = ParameterType::PARAMETER_INTEGER,   .description = "Joystick button to enable movement (int)"},
        {.name = "global_buttons.slow_button",                 .type = ParameterType::PARAMETER_INTEGER,   .description = "Joystick button to move at a slower speed (int)"},
        {.name = "global_buttons.slow_modifier",               .type = ParameterType::PARAMETER_DOUBLE,    .description = "Multiplier to apply to speeds when the slow button is held (double)"},
        {.name = "servo_twist_topic",                          .type = ParameterType::PARAMETER_STRING,    .description = "Topic to publish cartesian movements to (string)"},
        {.name = "servo_joint_topic",                          .type = ParameterType::PARAMETER_STRING,    .description = "Topic to publish joint movements to (string)"},
        {.name = "joy_topic",                                  .type = ParameterType::PARAMETER_STRING,    .description = "Topic to read Joy messages from (string)"},
        {.name = "gripper.open_button",                        .type = ParameterType::PARAMETER_INTEGER,   .description = "Joystick button to open the gripper (int)"},
        {.name = "gripper.close_button",                       .type = ParameterType::PARAMETER_INTEGER,   .description = "Joystick button to close the gripper (int)"},
        {.name = "gripper.speed",                              .type = ParameterType::PARAMETER_DOUBLE,    .description = "Speed to move the gripper at when a button is held, in (% of range)/s (double)"},
        {.name = "gripper.min",                                .type = ParameterType::PARAMETER_DOUBLE,    .description = "Minimum value to allow gripper to be set to, also used in conjunction with gripper_max to determine the range for gripper_speed (double)"},
        {.name = "gripper.max",                                .type = ParameterType::PARAMETER_DOUBLE,    .description = "Maximum value to allow gripper to be set to, also used in conjunction with gripper_min to determine the range for gripper_speed (double)"},
        {.name = "gripper.servo_twist_topic",                  .type = ParameterType::PARAMETER_STRING,    .description = "Topic to publish gripper cartesian movements to (string)"},
        {.name = "gripper.servo_joint_topic",                  .type = ParameterType::PARAMETER_STRING,    .description = "Topic to publish gripper joint movements to (string)"},
        {.name = "wrist_buttons.pitch_up",                     .type = ParameterType::PARAMETER_INTEGER,   .description = "Joystick button to pitch the wrist up (int)"},
        {.name = "wrist_buttons.pitch_down",                   .type = ParameterType::PARAMETER_INTEGER,   .description = "Joystick button to pitch the wrist down (int)"},
        {.name = "wrist_buttons.roll_left",                    .type = ParameterType::PARAMETER_INTEGER,   .description = "Joystick button to roll the wrist left (int)"},
        {.name = "wrist_buttons.roll_right",                   .type = ParameterType::PARAMETER_INTEGER,   .description = "Joystick button to roll the wrist right (int)"},
        {.name = "cartesian_control.axis_x.joystick_axis",     .type = ParameterType::PARAMETER_INTEGER,   .description = "Joystick axis corresponding the X axis (int)"},
        {.name = "cartesian_control.axis_y.joystick_axis",     .type = ParameterType::PARAMETER_INTEGER,   .description = "Joystick axis corresponding to the Y axis (int)"},
        {.name = "cartesian_control.axis_z.joystick_axis",     .type = ParameterType::PARAMETER_INTEGER,   .description = "Joystick axis corresponding to the Z axis (int)"},
        {.name = "cartesian_control.axis_x.invert",            .type = ParameterType::PARAMETER_BOOL,      .description = "Invert the joystick values corresponding to the X axis (bool)"},
        {.name = "cartesian_control.axis_y.invert",            .type = ParameterType::PARAMETER_BOOL,      .description = "Invert the joystick values corresponding to the Y axis (bool)"},
        {.name = "cartesian_control.axis_z.invert",            .type = ParameterType::PARAMETER_BOOL,      .description = "Invert the joystick values corresponding to the Z axis (bool)"},
        {.name = "joint_control.base.joystick_axis",           .type = ParameterType::PARAMETER_INTEGER,   .description = "Joystick axis corresponding the base axis (int)"},
        {.name = "joint_control.pitch.joystick_axis",          .type = ParameterType::PARAMETER_INTEGER,   .description = "Joystick axis corresponding to the pitch axis (int)"},
        {.name = "joint_control.elbow.joystick_axis",          .type = ParameterType::PARAMETER_INTEGER,   .description = "Joystick axis corresponding to the elbow axis (int)"},
        {.name = "joint_control.base.invert",                  .type = ParameterType::PARAMETER_BOOL,      .description = "Invert the joystick values corresponding to the base axis (bool)"},
        {.name = "joint_control.pitch.invert",                 .type = ParameterType::PARAMETER_BOOL,      .description = "Invert the joystick values corresponding to the pitch axis (bool)"},
        {.name = "joint_control.elbow.invert",                 .type = ParameterType::PARAMETER_BOOL,      .description = "Invert the joystick values corresponding to the elbow axis (bool)"},
    };

    static constexpr int PUBLISHER_QUEUE_DEPTH = 10;

    JoystickTeleopNode();

protected:
    void initializeParameters();

    void handleJoy(const sensor_msgs::msg::Joy::ConstSharedPtr& msg);

    void handleJointMode(const sensor_msgs::msg::Joy::ConstSharedPtr& msg, double scale);
    void handleCartesianMode(const sensor_msgs::msg::Joy::ConstSharedPtr& msg, double scale);
    void handleMacroMode(const sensor_msgs::msg::Joy::ConstSharedPtr& msg, double scale);
    void zeroJointMode(const sensor_msgs::msg::Joy::ConstSharedPtr& msg);
    void zeroCartesianMode(const sensor_msgs::msg::Joy::ConstSharedPtr& msg);
    void zeroMacroMode(const sensor_msgs::msg::Joy::ConstSharedPtr& msg);

    void sendValues2(const control_msgs::msg::JointJog& twist1, bool allow_zero);
    void sendValues(const geometry_msgs::msg::TwistStamped& twist1, const geometry_msgs::msg::TwistStamped& twist2, const geometry_msgs::msg::TwistStamped& twist_gripper, const std_msgs::msg::Float64MultiArray& gripper_values, bool allow_zero);

    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr servo_twist_publisher;
    rclcpp::Publisher<control_msgs::msg::JointJog>::SharedPtr servo_joint_publisher;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr gripper_servo_twist_publisher;
    rclcpp::Publisher<control_msgs::msg::JointJog>::SharedPtr gripper_servo_joint_publisher;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_subscriber;

    // Should be treated as const, not const because initializing with initializer list was inconvenient and ugly
    size_t deadman_button;
    size_t slow_button;
    size_t gripper_open_button;
    size_t gripper_close_button;
    size_t wrist_pitch_up_button;
    size_t wrist_pitch_down_button;
    size_t wrist_roll_left_button;
    size_t wrist_roll_right_button;
    size_t axis_x_joystick_axis;
    size_t axis_y_joystick_axis;
    size_t axis_z_joystick_axis;
    bool axis_x_invert;
    bool axis_y_invert;
    bool axis_z_invert;
    size_t axis_jog_base;
    size_t axis_jog_pitch;
    size_t axis_jog_elbow;
    bool axis_jog_base_invert;
    bool axis_jog_pitch_invert;
    bool axis_jog_elbow_invert;
    double gripper_speed;
    double slow_modifier;
    double gripper_min;
    double gripper_max;
    std::string servo_twist_topic;
    std::string servo_joint_topic;
    std::string servo_twist_topic_gripper;
    std::string servo_joint_topic_gripper;
    std::string joy_topic;

    std_msgs::msg::Float64MultiArray last_gripper;
    std::chrono::steady_clock::time_point last_time;
    bool gripper_moving;

    // gripper_speed converted from (% of range)/s to (servo units)/s
    // E.g. a speed of 0.2 for a servo going from 0 to 180 would convert to 36 (servo units)/s
    double gripper_speed_converted;

    bool movement_enabled;
};


#endif //ARM_FIRMWARE_JOYSTICK_TELEOP_NODE_HPP
