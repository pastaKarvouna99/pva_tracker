/*********************************
 * Created by cc on 2020/8/4.
 * Direct ROS 2 Humble port.
 *
 * Arms the drone, enters OFFBOARD, takes off, then
 * tracks PVA commands in ENU using attitude control.
 *
 * IMPORTANT: Simulation only!
 ********************************/

#include <rclcpp/rclcpp.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <mavros_msgs/msg/attitude_target.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/srv/command_bool.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <Eigen/Eigen>
#include <cmath>
#include <functional>
#include <memory>

#define GRAVITATIONAL_ACC 9.81
#define MAX_A 5.0

using namespace Eigen;

Vector3d vectorElementMultiply(Vector3d v1, Vector3d v2)
{
    Vector3d result;
    result << v1(0)*v2(0), v1(1)*v2(1), v1(2)*v2(2);
    return result;
}

void vector3dLimit(Vector3d &v, double limit)
{
    if (limit > 0) {
        for (int i = 0; i < 3; i++) {
            v(i) = fabs(v(i)) > limit ?
                (v(i) > 0 ? limit : -limit) : v(i);
        }
    }
}

class PVATracker : public rclcpp::Node
{
public:
    PVATracker() : Node("tracker")
    {
        configure();

        state_sub_ = create_subscription<mavros_msgs::msg::State>(
            "/state", 10,
            std::bind(&PVATracker::stateCallback, this,
                      std::placeholders::_1));

        position_sub_ =
            create_subscription<geometry_msgs::msg::PoseStamped>(
                "/local_position/pose", rclcpp::SensorDataQoS(),
                std::bind(&PVATracker::positionCallback, this,
                          std::placeholders::_1));

        velocity_sub_ =
            create_subscription<geometry_msgs::msg::TwistStamped>(
                "/local_position/velocity_local", rclcpp::SensorDataQoS(),
                std::bind(&PVATracker::velocityCallback, this,
                          std::placeholders::_1));

        pva_sub_ =
            create_subscription<trajectory_msgs::msg::JointTrajectoryPoint>(
                "/pva_setpoint", 10,
                std::bind(&PVATracker::pvaCallback, this,
                          std::placeholders::_1));

        att_ctrl_pub_ =
            create_publisher<mavros_msgs::msg::AttitudeTarget>(
                "/setpoint_raw/attitude", 10);

        odom_sp_enu_pub_ =
            create_publisher<nav_msgs::msg::Odometry>(
                "/odom_sp_enu", 10);

        pose_sp_pub_ =
            create_publisher<geometry_msgs::msg::PoseStamped>(
                "/setpoint_position/local", 10);

        arming_client_ =
            create_client<mavros_msgs::srv::CommandBool>(
                "/cmd/arming");

        set_mode_client_ =
            create_client<mavros_msgs::srv::SetMode>(
                "/set_mode");

        take_off_position_.pose.position.x = 0.0;
        take_off_position_.pose.position.y = 0.0;
        take_off_position_.pose.position.z = 1.2;
        take_off_position_.pose.orientation.w = 1.0;

        current_p_ <<
            take_off_position_.pose.position.x,
            take_off_position_.pose.position.y,
            take_off_position_.pose.position.z;
    }

    bool poseUpdated() const
    {
        return pose_updated_;
    }

    bool trackingReady() const
    {
        return current_p_(2) > 0.6 && pva_topic_received_;
    }

    void initializeTakeoff()
    {
        take_off_position_.pose.position.x = current_p_(0);
        take_off_position_.pose.position.y = current_p_(1);
        last_request_ = now();
    }

    void takeoffStep()
    {
        auto current_time = now();

        if (current_state_.mode != "OFFBOARD" &&
            (current_time - last_request_).seconds() > 5.0)
        {
            if (set_mode_client_->service_is_ready()) {
                auto request =
                    std::make_shared<mavros_msgs::srv::SetMode::Request>();
                request->custom_mode = "OFFBOARD";

                set_mode_client_->async_send_request(
                    request,
                    [this](
                        rclcpp::Client<mavros_msgs::srv::SetMode>::
                        SharedFuture future)
                    {
                        if (future.get()->mode_sent) {
                            RCLCPP_INFO(
                                get_logger(), "Offboard enabled");
                        }
                    });
            }

            last_request_ = current_time;
        }
        else if (!current_state_.armed &&
                 (current_time - last_request_).seconds() > 5.0)
        {
            if (arming_client_->service_is_ready()) {
                auto request =
                    std::make_shared<mavros_msgs::srv::CommandBool::Request>();
                request->value = true;

                arming_client_->async_send_request(
                    request,
                    [this](
                        rclcpp::Client<mavros_msgs::srv::CommandBool>::
                        SharedFuture future)
                    {
                        if (future.get()->success) {
                            RCLCPP_INFO(
                                get_logger(), "Vehicle armed");
                        }
                    });
            }

            last_request_ = current_time;
        }

        take_off_position_.header.stamp = current_time;
        pose_sp_pub_->publish(take_off_position_);
    }

private:
    void configure()
    {
        // Original cfg/pid.cfg defaults.
        position_error_p_ <<
            declare_parameter<double>("position_p_xy", 2.0),
            get_parameter("position_p_xy").as_double(),
            declare_parameter<double>("position_p_z", 3.0);

        position_error_d_ <<
            declare_parameter<double>("position_d_xy", 0.01),
            get_parameter("position_d_xy").as_double(),
            declare_parameter<double>("position_d_z", 0.03);

        position_error_i_ <<
            declare_parameter<double>("position_i_xy", 0.05),
            get_parameter("position_i_xy").as_double(),
            declare_parameter<double>("position_i_z", 0.4);

        p_i_acc_error_limit_ =
            declare_parameter<double>("p_i_acc_error_limit", 0.3);

        velocity_error_p_ <<
            declare_parameter<double>("velocity_p_xy", 1.6),
            get_parameter("velocity_p_xy").as_double(),
            declare_parameter<double>("velocity_p_z", 1.1);

        velocity_error_d_ <<
            declare_parameter<double>("velocity_d_xy", 0.01),
            get_parameter("velocity_d_xy").as_double(),
            declare_parameter<double>("velocity_d_z", 0.01);

        velocity_error_i_ <<
            declare_parameter<double>("velocity_i_xy", 0.06),
            get_parameter("velocity_i_xy").as_double(),
            declare_parameter<double>("velocity_i_z", 0.04);

        v_i_acc_error_limit_ =
            declare_parameter<double>("v_i_acc_error_limit", 0.1);

        thrust_factor_ =
            declare_parameter<double>("hover_thrust_factor_min", 0.068);

        // These exist in the original configuration but are
        // not used in the original controller calculations.
        declare_parameter<double>("position_ff_xy", 0.8);
        declare_parameter<double>("hover_thrust_factor_max", 0.068);
        declare_parameter<double>("flight_time_minute", 5.0);
        declare_parameter<double>("stand_by_time_minute", 30.0);
    }

    void stateCallback(
        const mavros_msgs::msg::State::SharedPtr msg)
    {
        current_state_ = *msg;
    }

    void positionCallback(
        const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        // ENU frame
        current_p_ <<
            msg->pose.position.x,
            msg->pose.position.y,
            msg->pose.position.z;

        current_att_.w() = msg->pose.orientation.w;
        current_att_.x() = msg->pose.orientation.x;
        current_att_.y() = msg->pose.orientation.y;
        current_att_.z() = msg->pose.orientation.z;

        double current_time = now().seconds();

        if (!time_counter_initialized_) {
            last_time_ = current_time;
            time_counter_initialized_ = true;
        } else {
            if (current_state_.armed &&
                msg->pose.position.z > 0.2)
            {
                flight_time_second_ += current_time - last_time_;
            } else {
                stand_by_time_second_ += current_time - last_time_;
            }

            last_time_ = current_time;
        }

        pose_updated_ = true;
    }

    void velocityCallback(
        const geometry_msgs::msg::TwistStamped::SharedPtr msg)
    {
        // ENU frame
        current_v_ <<
            msg->twist.linear.x,
            msg->twist.linear.y,
            msg->twist.linear.z;
    }

    void pvaCallback(
        const trajectory_msgs::msg::JointTrajectoryPoint::SharedPtr msg)
    {
        if (msg->positions.size() < 4 ||
            msg->velocities.size() < 3 ||
            msg->accelerations.size() < 3)
        {
            RCLCPP_WARN(
                get_logger(), "Incomplete PVA setpoint received");
            return;
        }

        pva_topic_received_ = true;

        mavros_msgs::msg::AttitudeTarget att_setpoint;

        // No coordinate transfer. Input is ENU.
        planned_p_ <<
            msg->positions[0],
            msg->positions[1],
            msg->positions[2];

        planned_yaw_ = msg->positions[3];

        planned_v_ <<
            msg->velocities[0],
            msg->velocities[1],
            msg->velocities[2];

        planned_a_ <<
            msg->accelerations[0],
            msg->accelerations[1],
            msg->accelerations[2];

        // Publish the original odometry setpoint for recording.
        nav_msgs::msg::Odometry odom_sp_enu;
        odom_sp_enu.header.stamp = now();

        odom_sp_enu.pose.pose.position.x = planned_p_(0);
        odom_sp_enu.pose.pose.position.y = planned_p_(1);
        odom_sp_enu.pose.pose.position.z = planned_p_(2);

        odom_sp_enu.twist.twist.linear.x = planned_v_(0);
        odom_sp_enu.twist.twist.linear.y = planned_v_(1);
        odom_sp_enu.twist.twist.linear.z = planned_v_(2);

        odom_sp_enu_pub_->publish(odom_sp_enu);

        // Original cascaded position/velocity PID.
        Vector3d p_error = planned_p_ - current_p_;
        Vector3d delt_p_error = p_error - p_error_last_;

        planned_v_ +=
            vectorElementMultiply(p_error, position_error_p_) +
            vectorElementMultiply(delt_p_error, position_error_d_) +
            vectorElementMultiply(
                p_error_accumulate_, position_error_i_);

        Vector3d v_error = planned_v_ - current_v_;

        if (if_init_) {
            if_init_ = false;
            p_error_last_ = p_error;
            v_error_last_ = v_error;
            p_error_accumulate_ = p_error;
            v_error_accumulate_ = v_error;
            return;
        }

        Vector3d delt_v_error = v_error - v_error_last_;

        p_error_accumulate_ += p_error;
        v_error_accumulate_ += v_error;

        vector3dLimit(
            p_error_accumulate_, p_i_acc_error_limit_);
        vector3dLimit(
            v_error_accumulate_, v_i_acc_error_limit_);

        Vector3d a_fb =
            vectorElementMultiply(v_error, velocity_error_p_) +
            vectorElementMultiply(delt_v_error, velocity_error_d_) +
            vectorElementMultiply(
                v_error_accumulate_, velocity_error_i_);

        // Original acceleration feedback saturation.
        for (int i = 0; i < 3; i++) {
            if (fabs(a_fb(i)) > 5.0) {
                a_fb(i) = 5.0 * a_fb(i) / fabs(a_fb(i));
            }
        }

        p_error_last_ = p_error;
        v_error_last_ = v_error;

        Vector3d z_w_norm(0, 0, 1.0);

        Vector3d a_des_no_gravity = a_fb + planned_a_;

        if (a_des_no_gravity.norm() > MAX_A) {
            a_des_no_gravity /=
                (a_des_no_gravity.norm() / MAX_A);
        }

        Vector3d a_des =
            a_des_no_gravity + GRAVITATIONAL_ACC * z_w_norm;

        // Original thrust direction and yaw construction.
        Eigen::Vector3d expected_thrust = a_des;
        double expected_yaw = planned_yaw_;

        Eigen::Vector3d body_x, body_y, body_z;

        if (expected_thrust.norm() > 0.00001f) {
            body_z =
                expected_thrust / expected_thrust.norm();
        } else {
            body_z << 0.f, 0.f, 1.f;
        }

        Eigen::Vector3d y_C(
            -sin(expected_yaw),
            cos(expected_yaw),
            0.0f);

        if (fabs(body_z(2)) > 0.000001) {
            body_x = y_C.cross(body_z);

            if (body_z(2) < 0.0f) {
                body_x = -body_x;
            }
        } else {
            body_x = Eigen::Vector3d::Zero();
            body_x(2) = 1.0f;
        }

        body_y = body_z.cross(body_x);

        Eigen::Matrix3d rotation_matrix;

        for (int i = 0; i < 3; i++) {
            rotation_matrix(i, 0) = body_x(i);
            rotation_matrix(i, 1) = body_y(i);
            rotation_matrix(i, 2) = body_z(i);
        }

        Quaterniond q_target;
        q_target = rotation_matrix;

        // Original thrust calculation.
        double thrust_des = a_des.norm() * thrust_factor_;

        att_setpoint.header.stamp = now();
        att_setpoint.type_mask = 7;

        att_setpoint.orientation.w = q_target.w();
        att_setpoint.orientation.x = q_target.x();
        att_setpoint.orientation.y = q_target.y();
        att_setpoint.orientation.z = q_target.z();

        att_setpoint.thrust = thrust_des;

        // Original message leaves type_mask at its default 0.
        // Preserve that behavior rather than change controller semantics.
        att_ctrl_pub_->publish(att_setpoint);

        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "Attitude Quaternion Setpoint: "
            "w=%f x=%f y=%f z=%f thrust=%f",
            att_setpoint.orientation.w,
            att_setpoint.orientation.x,
            att_setpoint.orientation.y,
            att_setpoint.orientation.z,
            att_setpoint.thrust);
    }

    mavros_msgs::msg::State current_state_;

    Vector3d position_error_p_ = Vector3d::Zero();
    Vector3d position_error_d_ = Vector3d::Zero();
    Vector3d position_error_i_ = Vector3d::Zero();
    Vector3d velocity_error_p_ = Vector3d::Zero();
    Vector3d velocity_error_d_ = Vector3d::Zero();
    Vector3d velocity_error_i_ = Vector3d::Zero();

    double p_i_acc_error_limit_ = 0.0;
    double v_i_acc_error_limit_ = 0.0;
    double thrust_factor_ = 0.0;

    Vector3d planned_p_ = Vector3d::Zero();
    Vector3d planned_v_ = Vector3d::Zero();
    Vector3d planned_a_ = Vector3d::Zero();

    double planned_yaw_ = 0.0;

    Vector3d current_p_ = Vector3d::Zero();
    Vector3d current_v_ = Vector3d::Zero();

    Quaterniond current_att_ = Quaterniond::Identity();

    Vector3d p_error_last_ = Vector3d::Zero();
    Vector3d v_error_last_ = Vector3d::Zero();
    Vector3d p_error_accumulate_ = Vector3d::Zero();
    Vector3d v_error_accumulate_ = Vector3d::Zero();

    bool if_init_ = true;
    bool pva_topic_received_ = false;
    bool pose_updated_ = false;
    bool time_counter_initialized_ = false;

    double last_time_ = 0.0;
    double flight_time_second_ = 0.0;
    double stand_by_time_second_ = 0.0;

    rclcpp::Time last_request_{0, 0, RCL_ROS_TIME};

    geometry_msgs::msg::PoseStamped take_off_position_;

    rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr
        state_sub_;

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
        position_sub_;

    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr
        velocity_sub_;

    rclcpp::Subscription<
        trajectory_msgs::msg::JointTrajectoryPoint>::SharedPtr
        pva_sub_;

    rclcpp::Publisher<mavros_msgs::msg::AttitudeTarget>::SharedPtr
        att_ctrl_pub_;

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr
        odom_sp_enu_pub_;

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr
        pose_sp_pub_;

    rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr
        arming_client_;

    rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr
        set_mode_client_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<PVATracker>();

    rclcpp::WallRate loop_rate(20);

    // Wait for position, as in the original code.
    while (rclcpp::ok() && !node->poseUpdated()) {
        RCLCPP_INFO_THROTTLE(
            node->get_logger(), *node->get_clock(), 3000,
            "Waiting for position message ...");

        rclcpp::spin_some(node);
        loop_rate.sleep();
    }

    if (!rclcpp::ok()) {
        rclcpp::shutdown();
        return 0;
    }

    RCLCPP_INFO(
        node->get_logger(),
        "Position received. Vehicle will get into "
        "offboard mode and arm soon.");

    node->initializeTakeoff();

    // Original takeoff loop.
    while (rclcpp::ok()) {
        rclcpp::spin_some(node);

        if (node->trackingReady()) {
            RCLCPP_WARN(
                node->get_logger(),
                "PVA setpoint received, tracking started!");
            break;
        }

        node->takeoffStep();
        loop_rate.sleep();
    }

    // Original transition to callback-driven PVA tracking.
    if (rclcpp::ok()) {
        rclcpp::spin(node);
    }

    rclcpp::shutdown();
    return 0;
}
