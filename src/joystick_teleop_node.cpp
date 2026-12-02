//
// Created by Noah on 2024-08-18.
//

#include "umrt-arm-joystick-operator/joystick_teleop_node.hpp"
#include <boost/math/special_functions/sign.hpp>

// Helper functions
double getAxisValue(const sensor_msgs::msg::Joy::ConstSharedPtr& msg, const size_t axis);
int getButtonValue(const sensor_msgs::msg::Joy::ConstSharedPtr& msg, const size_t button);
double getButtonsAsAxisValue(const sensor_msgs::msg::Joy::ConstSharedPtr& msg, const size_t positive_button, const size_t negative_button);

JoystickTeleopNode::JoystickTeleopNode() : Node("joystick_teleop") {
    this->initializeParameters();
    this->last_gripper.data = { 0.0 };
    this->last_time = std::chrono::steady_clock::now();
    this->gripper_moving = false;

    // Initialize publishers
    this->servo_twist_publisher = this->create_publisher<geometry_msgs::msg::TwistStamped>(this->servo_twist_topic, JoystickTeleopNode::PUBLISHER_QUEUE_DEPTH);
    this->gripper_servo_twist_publisher = this->create_publisher<geometry_msgs::msg::TwistStamped>(this->servo_twist_topic_gripper, JoystickTeleopNode::PUBLISHER_QUEUE_DEPTH);
    this->servo_joint_publisher = this->create_publisher<control_msgs::msg::JointJog>(this->servo_joint_topic, JoystickTeleopNode::PUBLISHER_QUEUE_DEPTH);
    this->gripper_servo_joint_publisher = this->create_publisher<control_msgs::msg::JointJog>(this->servo_joint_topic_gripper, JoystickTeleopNode::PUBLISHER_QUEUE_DEPTH);
    // this->gripper_publisher = this->create_publisher<std_msgs::msg::Float64MultiArray>(this->gripper_topic, JoystickTeleopNode::PUBLISHER_QUEUE_DEPTH);
    this->joy_subscriber = this->create_subscription<sensor_msgs::msg::Joy>(
            this->joy_topic,
            10,
            [this](const sensor_msgs::msg::Joy::ConstSharedPtr& msg) { this->handleJoy(msg); }
    );

    // Convert gripper speed to (servo units)/s
    this->gripper_speed_converted = (this->gripper_max - this->gripper_min) * this->gripper_speed / 100.0;

    this->movement_enabled = false;
}

void JoystickTeleopNode::handleJoy(const sensor_msgs::msg::Joy::ConstSharedPtr& msg) {
    // Check that the deadman switch is engaged
    // Since buttons is an array, we need to check that it is longer than the deadman button index first
    if (msg->buttons.size() > this->deadman_button && msg->buttons[this->deadman_button]) {
        // TODO: Handle changing modes here.
        double scale = getButtonValue(msg, this->slow_button) ? this->slow_modifier : 1.0;

        this->handleJointMode(msg, scale);
        this->handleCartesianMode(msg, scale);
        this->handleMacroMode(msg, scale);
        movement_enabled = true;
        // end of function
            
        // // Construct the message (maybe refactor into a function)
        // auto twist_arm = geometry_msgs::msg::TwistStamped();
        // auto jog = control_msgs::msg::JointJog();
        // jog.duration = 1.0;
        // auto base_yaw = getAxisValue(msg, this->axis_jog_base) * multiplier;
        // auto base_pitch = getAxisValue(msg, this->axis_jog_pitch) * multiplier;
        // auto elbow_pitch = getAxisValue(msg, this->axis_jog_elbow) * multiplier;
        // auto wrist_pitch = getButtonsAsAxisValue(msg, this->wrist_pitch_down_button, this->wrist_pitch_up_button) * multiplier;
        // auto wrist_roll = getButtonsAsAxisValue(msg, this->wrist_roll_left_button, this->wrist_roll_right_button) * multiplier;
        // if (base_yaw != 0) {
        //     if (this->axis_jog_base_invert) base_yaw *= -1;
        //     jog.joint_names.emplace_back("base_yaw");
        //     jog.velocities.emplace_back(base_yaw);
        // }
        // if (base_pitch != 0) {
        //     if (this->axis_jog_pitch_invert) base_pitch *= -1;
        //     jog.joint_names.emplace_back("base_pitch");
        //     jog.velocities.emplace_back(base_pitch);
        // }
        // if (elbow_pitch != 0) {
        //     if (this->axis_jog_elbow_invert) elbow_pitch *= -1;
        //     jog.joint_names.emplace_back("elbow_pitch");
        //     jog.velocities.emplace_back(elbow_pitch);
        // }
        // if (wrist_pitch != 0) {
        //     jog.joint_names.emplace_back("wrist_pitch");
        //     jog.velocities.emplace_back(wrist_pitch);
        // }
        // if (wrist_roll != 0) {
        //     jog.joint_names.emplace_back("wrist_roll");
        //     jog.velocities.emplace_back(wrist_roll);
        // }
        // // twist_arm.twist.linear.x = getAxisValue(msg, this->axis_x_joystick_axis) * multiplier;
        // // twist_arm.twist.linear.y = getAxisValue(msg, this->axis_y_joystick_axis) * multiplier;
        // // twist_arm.twist.linear.z = getAxisValue(msg, this->axis_z_joystick_axis) * multiplier;
        // // twist_arm.header.frame_id = "base_link";
        // // twist_arm.header.stamp = this->get_clock()->now();
        // // auto twist_pitch = geometry_msgs::msg::TwistStamped();
        // // twist_pitch.twist.angular.z = getButtonsAsAxisValue(msg, this->wrist_pitch_down_button, this->wrist_pitch_up_button) * multiplier;
        // // twist_pitch.header.frame_id = "wrist_link";
        // // twist_pitch.header.stamp = twist_arm.header.stamp;
        // // auto twist_roll = geometry_msgs::msg::TwistStamped();
        // // twist_roll.twist.angular.x = getButtonsAsAxisValue(msg, this->wrist_roll_left_button, this->wrist_roll_right_button) * multiplier;
        // // twist_roll.header.frame_id = "wrist_link";
        // // twist_roll.header.stamp = twist_arm.header.stamp;
        // jog.header.frame_id = "base_link";
        // jog.header.stamp = this->get_clock()->now();
        // // invert axes
        // // if (this->axis_x_invert) {
        // //     twist_arm.twist.linear.x *= -1;
        // // }

        // // if (this->axis_y_invert) {
        // //     twist_arm.twist.linear.y *= -1;
        // // }

        // // if (this->axis_z_invert) {
        // //     twist_arm.twist.linear.z *= -1;
        // // }

        // std_msgs::msg::Float64MultiArray gripper;

        // // Calculate new gripper position
        // // <0: closing, 0: stopped, >0: opening
        // gripper.data = this->last_gripper.data;
        // int gripper_direction = getButtonValue(msg, this->gripper_open_button) - getButtonValue(msg, this->gripper_close_button);
        // if (gripper_direction) {
        //     // Direction is non-zero, therefore we need to move

        //     // Find current time
        //     std::chrono::steady_clock::time_point t = std::chrono::steady_clock::now();

        //     // If the gripper was already moving, then we can change the position this time step
        //     // If not, we need to note down the time and wait until the next time step to calculate how far to move
        //     if (this->gripper_moving) {
        //         // Calculate time since last gripper update
        //         std::chrono::duration<double> delta = t - this->last_time;

        //         // Apply the gripper velocity over this time
        //         // I don't want to blindly trust that the button value is normalized, so we extract the sign
        //         // An argument could be made that I shouldn't trust the joystick axes values either, but I don't think that is as big of a risk
        //         // As well, unlike the joystick axes the buttons are very easy to normalize
        //         gripper.data[0] = std::clamp(
        //                 gripper.data[0] += delta.count() * gripper_speed_converted * multiplier * boost::math::sign(gripper_direction),
        //                 this->gripper_min,
        //                 this->gripper_max
        //         );
        //     }
        //     else {
        //         // Gripper is supposed to be moving, but we are not guaranteed to have a correct last_time we can use to calculate the distance
        //         // Therefore we need to skip this step, but we can flag that we're supposed to be moving
        //         // Note that we do not have an extra step once the button is released, so this step is truly skipped
        //         this->gripper_moving = true;
        //     }

        //     // Save the current time
        //     this->last_time = t;
        // }
        // else {
        //     // The gripper is not being moved, change the flag to false
        //     this->gripper_moving = false;
        // }

        // // Publish the new values
        // RCLCPP_INFO(this->get_logger(), "Sending something");
        // this->sendValues2(jog, false);
        // // this->sendValues(twist_arm, twist_pitch, twist_roll, gripper, false);
    } else if (this->movement_enabled) {
        this->zeroJointMode(msg);
        this->zeroCartesianMode(msg);
        this->zeroMacroMode(msg);
        this->movement_enabled = false;
        // // Deadman switch no longer engaged, stop movement
        // this->gripper_moving = false;

        // auto jog = control_msgs::msg::JointJog();
        // jog.joint_names.emplace_back("base_yaw");
        // jog.velocities.emplace_back(0);
        // jog.joint_names.emplace_back("base_pitch");
        // jog.velocities.emplace_back(0);
        // jog.joint_names.emplace_back("elbow_pitch");
        // jog.velocities.emplace_back(0);
        // jog.joint_names.emplace_back("wrist_pitch");
        // jog.velocities.emplace_back(0);
        // jog.joint_names.emplace_back("wrist_roll");
        // jog.velocities.emplace_back(0);

        // jog.header.frame_id = "base_link";
        // jog.header.stamp = this->get_clock()->now();
        
        // geometry_msgs::msg::TwistStamped twist1;
        // geometry_msgs::msg::TwistStamped twist2;
        // geometry_msgs::msg::TwistStamped twist_roll;
        // twist1.header.frame_id = "base_link";
        // twist1.header.stamp = this->get_clock()->now();
        
        // twist2.header.frame_id = "wrist_link";
        // twist2.header.stamp = twist1.header.stamp;
        // twist_roll.header.frame_id = "wrist_link";
        // twist_roll.header.stamp = twist1.header.stamp;
        
        // this->sendValues2(jog, true);
        // // this->sendValues(twist1, twist2, twist_roll, this->last_gripper, true);
        // this->movement_enabled = false; // Needs to be after sendValues since that sets movement_enabled = true
    }
}

void JoystickTeleopNode::sendValues(const geometry_msgs::msg::TwistStamped& twist_arm, const geometry_msgs::msg::TwistStamped& twist_pitch, const geometry_msgs::msg::TwistStamped& twist_roll, const std_msgs::msg::Float64MultiArray& gripper, bool allow_zero) {
    // // Only send what is nonzero due to sending two messages to the same topic at the same time (twist_arm and twist_pitch) one overwrites the other
    // if (twist_arm.twist.linear.x != 0 || twist_arm.twist.linear.y != 0 || twist_arm.twist.linear.z != 0 || allow_zero) {
    //     this->servo_twist_publisher->publish(twist_arm);
    // }
    // if (twist_pitch.twist.angular.x != 0 || twist_pitch.twist.angular.y != 0 || twist_pitch.twist.angular.z != 0 || allow_zero) {
    //     this->servo_twist_publisher->publish(twist_pitch);
    // }
    // if (twist_roll.twist.angular.x != 0 || twist_roll.twist.angular.y != 0 || twist_roll.twist.angular.z != 0 || allow_zero) {
    //     this->gripper_servo_twist_publisher->publish(twist_roll);
    // }
    // this->gripper_publisher->publish(gripper);

    // this->movement_enabled = true;
    // this->last_gripper = gripper;
}

void JoystickTeleopNode::sendValues2(const control_msgs::msg::JointJog& twist_arm, bool allow_zero) {
    // Only send what is nonzero due to sending two messages to the same topic at the same time (twist_arm and twist_pitch) one overwrites the other
    this->servo_joint_publisher->publish(twist_arm);
    // if (twist_arm.twist.linear.x != 0 || twist_arm.twist.linear.y != 0 || twist_arm.twist.linear.z != 0 || allow_zero) {
    // }
    // if (twist_pitch.twist.angular.x != 0 || twist_pitch.twist.angular.y != 0 || twist_pitch.twist.angular.z != 0 || allow_zero) {
    //     this->servo_twist_publisher->publish(twist_pitch);
    // }
    // if (twist_roll.twist.angular.x != 0 || twist_roll.twist.angular.y != 0 || twist_roll.twist.angular.z != 0 || allow_zero) {
    //     this->gripper_servo_twist_publisher->publish(twist_roll);
    // }
    // this->gripper_publisher->publish(gripper);

    this->movement_enabled = true;
    // this->last_gripper = gripper;
}



void JoystickTeleopNode::handleJointMode(const sensor_msgs::msg::Joy::ConstSharedPtr& msg, double scale) {
    double vel_base_yaw,vel_base_pitch,vel_elbow_pitch,vel_wrist_pitch,vel_wrist_roll;
    
    vel_base_yaw = getAxisValue(msg, this->axis_jog_base);
    if (this->axis_jog_base_invert) vel_base_yaw *= -1;
    if (abs(vel_base_yaw) < 0.0001) vel_base_yaw = 0;

    vel_base_pitch = getAxisValue(msg, this->axis_jog_pitch);
    if (this->axis_jog_pitch_invert) vel_base_pitch *= -1;
    if (abs(vel_base_pitch) < 0.0001) vel_base_pitch = 0;

    vel_elbow_pitch = getAxisValue(msg, this->axis_jog_elbow);
    if (this->axis_jog_elbow_invert) vel_elbow_pitch *= -1;
    if (abs(vel_elbow_pitch) < 0.0001) vel_elbow_pitch = 0;

    vel_wrist_pitch = getButtonsAsAxisValue(msg, this->wrist_pitch_down_button, this->wrist_pitch_up_button);
    vel_wrist_roll = getButtonsAsAxisValue(msg, this->wrist_roll_left_button, this->wrist_roll_right_button);

    // Create message
    control_msgs::msg::JointJog jog = control_msgs::msg::JointJog();
    control_msgs::msg::JointJog jog_gripper = control_msgs::msg::JointJog();
    // Set header
    jog.header.stamp = this->get_clock()->now();
    jog.header.frame_id = "base_link";
    jog_gripper.header.stamp = this->get_clock()->now();
    jog_gripper.header.frame_id = "base_link";
    // Add joint names
    jog.joint_names.push_back("base_yaw");
    jog.joint_names.push_back("base_pitch");
    jog.joint_names.push_back("elbow_pitch");
    jog.joint_names.push_back("wrist_pitch");
    jog_gripper.joint_names.push_back("wrist_roll");
    // Add velocities
    jog.velocities.push_back(vel_base_yaw*scale);
    jog.velocities.push_back(vel_base_pitch*scale);
    jog.velocities.push_back(vel_elbow_pitch*scale);
    jog.velocities.push_back(vel_wrist_pitch*scale);
    jog_gripper.velocities.push_back(vel_wrist_roll*scale);
    jog.duration = 0.1;
    jog_gripper.duration = 0.1;
    // Publish
    this->servo_joint_publisher->publish(jog);
    this->gripper_servo_joint_publisher->publish(jog_gripper);
}

void JoystickTeleopNode::handleCartesianMode(const sensor_msgs::msg::Joy::ConstSharedPtr& msg, double scale) {}
void JoystickTeleopNode::handleMacroMode(const sensor_msgs::msg::Joy::ConstSharedPtr& msg, double scale) {}
void JoystickTeleopNode::zeroJointMode(const sensor_msgs::msg::Joy::ConstSharedPtr& msg) {
    // Create message
    control_msgs::msg::JointJog jog = control_msgs::msg::JointJog();
    control_msgs::msg::JointJog jog_gripper = control_msgs::msg::JointJog();
    // Set header
    jog.header.stamp = this->get_clock()->now();
    jog.header.frame_id = "base_link";
    jog_gripper.header.stamp = this->get_clock()->now();
    jog_gripper.header.frame_id = "base_link";
    // Add joint names
    jog.joint_names.push_back("base_yaw");
    jog.joint_names.push_back("base_pitch");
    jog.joint_names.push_back("elbow_pitch");
    jog.joint_names.push_back("wrist_pitch");
    jog_gripper.joint_names.push_back("wrist_roll");
    // Add velocities
    jog.velocities.push_back(0);
    jog.velocities.push_back(0);
    jog.velocities.push_back(0);
    jog.velocities.push_back(0);
    jog_gripper.velocities.push_back(0);
    jog.duration = 0.1;
    jog_gripper.duration = 0.1;
    // Publish
    this->servo_joint_publisher->publish(jog);
    this->gripper_servo_joint_publisher->publish(jog_gripper);
}
void JoystickTeleopNode::zeroCartesianMode(const sensor_msgs::msg::Joy::ConstSharedPtr& msg) {}
void JoystickTeleopNode::zeroMacroMode(const sensor_msgs::msg::Joy::ConstSharedPtr& msg) {}

void JoystickTeleopNode::initializeParameters() {
    RCLCPP_INFO(this->get_logger(), "Parameter initialization starting...");

    // These parameters do NOT have a default value, forcing them to be declared.
    for (int i = 0; i < DEFAULT_PARAMETERS.size(); i++) {
        ParameterDeclarationStruct param = DEFAULT_PARAMETERS.at(i);
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.dynamic_typing = false;
        descriptor.description = param.description;
        descriptor.read_only = true;
        switch (param.type) {
        case ParameterType::PARAMETER_INTEGER:
            this->declare_parameter<int>(param.name, descriptor);
            break;
        case ParameterType::PARAMETER_BOOL:
            this->declare_parameter<bool>(param.name, descriptor);
            break;
        case ParameterType::PARAMETER_STRING:
            this->declare_parameter<std::string>(param.name, descriptor);
            break;
        case ParameterType::PARAMETER_DOUBLE:
            this->declare_parameter<double>(param.name, descriptor);
            break;
        }
    }


    // Now load all parameters, as they are read only.
    this->deadman_button = this->get_parameter("global_buttons.deadman_button").as_int();
    this->slow_button = this->get_parameter("global_buttons.slow_button").as_int();
    this->gripper_open_button = this->get_parameter("gripper.open_button").as_int();
    this->gripper_close_button = this->get_parameter("gripper.close_button").as_int();
    this->wrist_pitch_up_button = this->get_parameter("wrist_buttons.pitch_up").as_int();
    this->wrist_pitch_down_button = this->get_parameter("wrist_buttons.pitch_down").as_int();
    this->wrist_roll_left_button = this->get_parameter("wrist_buttons.roll_left").as_int();
    this->wrist_roll_right_button = this->get_parameter("wrist_buttons.roll_right").as_int();
    this->axis_x_joystick_axis = this->get_parameter("cartesian_control.axis_x.joystick_axis").as_int();
    this->axis_y_joystick_axis = this->get_parameter("cartesian_control.axis_y.joystick_axis").as_int();
    this->axis_z_joystick_axis = this->get_parameter("cartesian_control.axis_z.joystick_axis").as_int();
    this->axis_x_invert = this->get_parameter("cartesian_control.axis_x.invert").as_bool();
    this->axis_y_invert = this->get_parameter("cartesian_control.axis_y.invert").as_bool();
    this->axis_z_invert = this->get_parameter("cartesian_control.axis_z.invert").as_bool();
    this->axis_jog_base = this->get_parameter("joint_control.base.joystick_axis").as_int();
    this->axis_jog_pitch = this->get_parameter("joint_control.pitch.joystick_axis").as_int();
    this->axis_jog_elbow = this->get_parameter("joint_control.elbow.joystick_axis").as_int();
    this->axis_jog_base_invert = this->get_parameter("joint_control.base.invert").as_bool();
    this->axis_jog_pitch_invert = this->get_parameter("joint_control.pitch.invert").as_bool();
    this->axis_jog_elbow_invert = this->get_parameter("joint_control.elbow.invert").as_bool();
    this->gripper_speed = this->get_parameter("gripper.speed").as_double();
    this->slow_modifier = this->get_parameter("global_buttons.slow_modifier").as_double();
    this->gripper_min = this->get_parameter("gripper.min").as_double();
    this->gripper_max = this->get_parameter("gripper.max").as_double();
    this->servo_twist_topic = this->get_parameter("servo_twist_topic").as_string();
    this->servo_joint_topic = this->get_parameter("servo_joint_topic").as_string();
    this->servo_twist_topic_gripper = this->get_parameter("gripper.servo_twist_topic").as_string();
    this->servo_joint_topic_gripper = this->get_parameter("gripper.servo_joint_topic").as_string();
    this->joy_topic = this->get_parameter("joy_topic").as_string();

    RCLCPP_INFO(this->get_logger(), "Parameters initialized!");
}

// Note: We will define our custom axis 99 to be used in our config files to be:
// (right trigger value) - (left trigger value)
// (axis #5) - (axis #4)
double getAxisValue(const sensor_msgs::msg::Joy::ConstSharedPtr& msg, const size_t axis) {
    // Ensure axis exists, return 0.0 if not. Note axis is size_t so always >= 0
    if (axis == 99) return (msg->axes.size() > 5) ? msg->axes[5]-msg->axes[4] : 0.0;
    return (msg->axes.size() > axis) ? msg->axes[axis] : 0.0;
}

int getButtonValue(const sensor_msgs::msg::Joy::ConstSharedPtr& msg, const size_t button) {
    // Ensure button exists, return 0 if not. Note button is size_t so always >= 0
    return (msg->buttons.size() > button) ? msg->buttons[button] : 0;
}

double getButtonsAsAxisValue(const sensor_msgs::msg::Joy::ConstSharedPtr& msg, const size_t positive_button, const size_t negative_button) {
    // Ensure buttons exists, return 0 if not. Note button is size_t so always >= 0
    return (msg->buttons.size() > positive_button && msg->buttons.size() > negative_button) ? (double)(msg->buttons[positive_button]-msg->buttons[negative_button]) : 0.0;
}