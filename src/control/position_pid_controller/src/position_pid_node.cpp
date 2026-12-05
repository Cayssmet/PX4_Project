#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"

#include "position_pid_controller/control_math.hpp"
#include "position_pid_controller/pid_axis.hpp"
#include "uav_interfaces/msg/vision_state.hpp"

namespace position_pid_controller
{

/**
 * @brief v4 统一水平 PID：地图航点模式 + K230 视觉模式。
 *
 * 两种模式共用同一套 `/pid/cmd_vel` 输出通道，只产生 map 坐标系下的
 * linear.x / linear.y：
 *   - 地图模式：跟踪 `/pid/target_pose` 给出的 map 固定点；
 *   - 视觉模式：把 `/k230/fire_state` 的机体系偏差经当前 yaw 旋转到 map 系。
 *
 * 高度由 px4_offboard 的 `altitude_mode=position_z` 负责，航向由 `hold_yaw_rad`
 * 锁死，因此本节点 linear.z 与 angular.z 恒为 0.0。任何输入失效都会立即
 * 输出零速度并令 control_valid=false，绝不回退到另一模式继续飞。
 */
class PositionPidNode : public rclcpp::Node
{
public:
  PositionPidNode()
  : Node("position_pid_controller")
  {
    map_frame_ = declare_parameter<std::string>("map_frame", "odom");
    control_rate_hz_ = declare_parameter<double>("control_rate_hz", 20.0);
    pose_timeout_ms_ = declare_parameter<int>("pose_timeout_ms", 500);
    valid_timeout_ms_ = declare_parameter<int>("valid_timeout_ms", 500);
    vision_timeout_ms_ = declare_parameter<int>("vision_timeout_ms", 500);
    print_status_ = declare_parameter<bool>("print_status", true);

    target_x_ = declare_parameter<double>("target_x", 0.0);
    target_y_ = declare_parameter<double>("target_y", 0.0);

    const double derivative_filter_alpha =
      declare_parameter<double>("derivative_filter_alpha", 0.8);

    const double x_kp = declare_parameter<double>("x_kp", 0.55);
    const double x_ki = declare_parameter<double>("x_ki", 0.0);
    const double x_kd = declare_parameter<double>("x_kd", 0.12);
    const double x_integral_limit = declare_parameter<double>("x_integral_limit", 0.5);
    const double x_output_limit = declare_parameter<double>("x_output_limit", 0.50);

    const double y_kp = declare_parameter<double>("y_kp", 0.55);
    const double y_ki = declare_parameter<double>("y_ki", 0.0);
    const double y_kd = declare_parameter<double>("y_kd", 0.12);
    const double y_integral_limit = declare_parameter<double>("y_integral_limit", 0.5);
    const double y_output_limit = declare_parameter<double>("y_output_limit", 0.50);

    min_xy_speed_ = declare_parameter<double>("min_xy_speed", 0.0);
    max_xy_speed_ = declare_parameter<double>("max_xy_speed", 0.35);
    max_xy_accel_ = declare_parameter<double>("max_xy_accel", 0.35);

    const double position_enter_tolerance =
      declare_parameter<double>("position_enter_tolerance", 0.08);
    const double position_exit_tolerance =
      declare_parameter<double>("position_exit_tolerance", 0.12);

    const double vision_forward_kp =
      declare_parameter<double>("vision_forward_kp", 0.70);
    const double vision_forward_ki =
      declare_parameter<double>("vision_forward_ki", 0.0);
    const double vision_forward_kd =
      declare_parameter<double>("vision_forward_kd", 0.05);
    const double vision_left_kp =
      declare_parameter<double>("vision_left_kp", 0.70);
    const double vision_left_ki =
      declare_parameter<double>("vision_left_ki", 0.0);
    const double vision_left_kd =
      declare_parameter<double>("vision_left_kd", 0.05);
    const double vision_integral_limit =
      declare_parameter<double>("vision_integral_limit", 0.3);
    const double vision_axis_output_limit =
      declare_parameter<double>("vision_axis_output_limit", 0.30);
    const double vision_derivative_filter_alpha =
      declare_parameter<double>("vision_derivative_filter_alpha", 0.8);
    vision_min_xy_speed_ = declare_parameter<double>("vision_min_xy_speed", 0.0);
    vision_max_xy_speed_ = declare_parameter<double>("vision_max_xy_speed", 0.20);
    const double vision_enter_tolerance =
      declare_parameter<double>("vision_enter_tolerance", 0.05);
    const double vision_exit_tolerance =
      declare_parameter<double>("vision_exit_tolerance", 0.08);

    validate_node_parameters();

    x_pid_ = std::make_unique<PidAxis>(
      x_kp, x_ki, x_kd, x_integral_limit, x_output_limit,
      derivative_filter_alpha);
    y_pid_ = std::make_unique<PidAxis>(
      y_kp, y_ki, y_kd, y_integral_limit, y_output_limit,
      derivative_filter_alpha);
    vision_forward_pid_ = std::make_unique<PidAxis>(
      vision_forward_kp, vision_forward_ki, vision_forward_kd,
      vision_integral_limit, vision_axis_output_limit,
      vision_derivative_filter_alpha);
    vision_left_pid_ = std::make_unique<PidAxis>(
      vision_left_kp, vision_left_ki, vision_left_kd,
      vision_integral_limit, vision_axis_output_limit,
      vision_derivative_filter_alpha);

    position_hold_ = std::make_unique<HysteresisHold>(
      position_enter_tolerance, position_exit_tolerance);
    vision_position_hold_ = std::make_unique<HysteresisHold>(
      vision_enter_tolerance, vision_exit_tolerance);

    cmd_vel_publisher_ =
      create_publisher<geometry_msgs::msg::TwistStamped>("/pid/cmd_vel", 10);
    control_valid_publisher_ =
      create_publisher<std_msgs::msg::Bool>("/pid/control_valid", 10);
    target_reached_publisher_ =
      create_publisher<std_msgs::msg::Bool>("/pid/target_reached", 10);
    visual_control_active_publisher_ =
      create_publisher<std_msgs::msg::Bool>("/pid/visual_control_active", 10);

    const auto reliable_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    pose_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/map/current_pose", reliable_qos,
      std::bind(&PositionPidNode::pose_callback, this, std::placeholders::_1));
    pose_valid_subscription_ = create_subscription<std_msgs::msg::Bool>(
      "/map/current_pose_valid", reliable_qos,
      std::bind(&PositionPidNode::pose_valid_callback, this, std::placeholders::_1));
    target_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/pid/target_pose", reliable_qos,
      std::bind(&PositionPidNode::target_callback, this, std::placeholders::_1));
    visual_mode_subscription_ = create_subscription<std_msgs::msg::Bool>(
      "/pid/visual_mode", reliable_qos,
      std::bind(&PositionPidNode::visual_mode_callback, this, std::placeholders::_1));
    vision_state_subscription_ = create_subscription<uav_interfaces::msg::VisionState>(
      "/k230/fire_state", reliable_qos,
      std::bind(&PositionPidNode::vision_state_callback, this, std::placeholders::_1));

    const auto timer_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / control_rate_hz_));
    control_timer_ = create_wall_timer(
      timer_period, std::bind(&PositionPidNode::control_timer_callback, this));

    RCLCPP_INFO(
      get_logger(),
      "v2.0.0 统一水平 PID 已启动：map_frame=%s，频率=%.1f Hz，初始目标=(%.3f, %.3f) m",
      map_frame_.c_str(), control_rate_hz_, target_x_, target_y_);
    RCLCPP_INFO(
      get_logger(),
      "地图模式 max=%.2f m/s + %.2f m/s^2；视觉模式 max=%.2f m/s + %.2f m/s^2；"
      "angular.z 恒为 0（航向由 px4_offboard hold_yaw_rad 锁定）",
      max_xy_speed_, max_xy_accel_, vision_max_xy_speed_, max_xy_accel_);
  }

private:
  void validate_node_parameters() const
  {
    if (map_frame_.empty()) {
      throw std::invalid_argument("map_frame 不能为空");
    }
    if (!std::isfinite(control_rate_hz_) || control_rate_hz_ <= 0.0) {
      throw std::invalid_argument("control_rate_hz 必须大于 0");
    }
    if (pose_timeout_ms_ <= 0 || valid_timeout_ms_ <= 0 || vision_timeout_ms_ <= 0) {
      throw std::invalid_argument("所有输入超时参数必须大于 0");
    }
    if (!std::isfinite(target_x_) || !std::isfinite(target_y_)) {
      throw std::invalid_argument("YAML 初始目标必须是有限数值");
    }
    validate_speed_limits(min_xy_speed_, max_xy_speed_);
    validate_speed_limits(vision_min_xy_speed_, vision_max_xy_speed_);
    if (!std::isfinite(max_xy_accel_) || max_xy_accel_ <= 0.0) {
      throw std::invalid_argument("max_xy_accel 必须是大于 0 的有限数值");
    }
  }

  static bool quaternion_to_yaw(
    const geometry_msgs::msg::Quaternion & orientation, double & yaw)
  {
    if (!std::isfinite(orientation.x) || !std::isfinite(orientation.y) ||
      !std::isfinite(orientation.z) || !std::isfinite(orientation.w))
    {
      return false;
    }

    tf2::Quaternion quaternion(
      orientation.x, orientation.y, orientation.z, orientation.w);
    const double norm_squared = quaternion.length2();
    if (!std::isfinite(norm_squared) || norm_squared < 1.0e-12) {
      return false;
    }
    quaternion.normalize();

    double roll = 0.0;
    double pitch = 0.0;
    tf2::Matrix3x3(quaternion).getRPY(roll, pitch, yaw);
    (void)roll;
    (void)pitch;
    return std::isfinite(yaw);
  }

  void pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr message)
  {
    if (message->header.frame_id != map_frame_) {
      has_pose_ = false;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "拒绝当前位姿：frame_id 应为 '%s'，实际为 '%s'",
        map_frame_.c_str(), message->header.frame_id.c_str());
      return;
    }

    const auto & position = message->pose.position;
    double yaw = 0.0;
    if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
      !std::isfinite(position.z) ||
      !quaternion_to_yaw(message->pose.orientation, yaw))
    {
      has_pose_ = false;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "拒绝当前位姿：x/y/z 或姿态四元数非法");
      return;
    }

    current_x_ = position.x;
    current_y_ = position.y;
    current_yaw_ = wrap_angle(yaw);
    current_pose_stamp_ = rclcpp::Time(
      message->header.stamp, get_clock()->get_clock_type());
    has_pose_ = true;
  }

  void pose_valid_callback(const std_msgs::msg::Bool::SharedPtr message)
  {
    pose_valid_ = message->data;
    has_pose_valid_message_ = true;
    pose_valid_received_time_ = now();
  }

  void target_callback(const geometry_msgs::msg::PoseStamped::SharedPtr message)
  {
    if (message->header.frame_id != map_frame_) {
      RCLCPP_WARN(
        get_logger(), "拒绝目标：frame_id 应为 '%s'，实际为 '%s'",
        map_frame_.c_str(), message->header.frame_id.c_str());
      return;
    }

    const auto & position = message->pose.position;
    if (!std::isfinite(position.x) || !std::isfinite(position.y)) {
      RCLCPP_WARN(get_logger(), "拒绝目标：x/y 不是有限数值");
      return;
    }

    // 目标四元数不参与控制：航向由 px4_offboard 的 hold_yaw_rad 锁定，
    // 因此这里既不校验也不读取 orientation。
    const double delta = std::hypot(position.x - target_x_, position.y - target_y_);
    if (delta <= kSmallNumber) {
      return;
    }

    target_x_ = position.x;
    target_y_ = position.y;
    // 新航点要清掉积分/微分历史，但保留上一周期发布速度，让加速度斜坡
    // 从当前速度平滑过渡，避免换点瞬间速度跳变。视觉模式下地图目标不参与
    // 控制，不能因为收到航点而清掉正在工作的视觉 PID 状态。
    if (!visual_mode_selected_) {
      reset_controller_state();
    }
    RCLCPP_INFO(
      get_logger(), "收到地图目标：x=%.3f m, y=%.3f m", target_x_, target_y_);
  }

  void visual_mode_callback(const std_msgs::msg::Bool::SharedPtr message)
  {
    const bool requested = message->data;
    if (has_visual_mode_message_ && requested == visual_mode_selected_) {
      return;
    }
    has_visual_mode_message_ = true;
    visual_mode_selected_ = requested;
    reset_controller_state();
    reset_output_speed();
    RCLCPP_INFO(
      get_logger(), "PID 已切换到%s模式",
      visual_mode_selected_ ? "K230 视觉" : "地图航点");
  }

  void vision_state_callback(
    const uav_interfaces::msg::VisionState::SharedPtr message)
  {
    vision_online_ = message->online;
    vision_found_ = message->found;
    vision_off_x_ = message->off_x_m;
    vision_off_y_ = message->off_y_m;
    // 用本机接收时间判断新鲜度，不要求 K230/桥接节点与本机时钟严格同步。
    vision_state_received_time_ = now();
    has_vision_state_ = true;
  }

  static bool invalid_age(
    const rclcpp::Time & current_time,
    const rclcpp::Time & received_time,
    int timeout_ms)
  {
    const double age_ms = (current_time - received_time).seconds() * 1000.0;
    return !std::isfinite(age_ms) || age_ms < 0.0 ||
           age_ms > static_cast<double>(timeout_ms);
  }

  std::string common_invalid_reason(const rclcpp::Time & current_time) const
  {
    if (!has_pose_) {
      return "尚未收到合法的 /map/current_pose";
    }
    if (!has_pose_valid_message_) {
      return "尚未收到 /map/current_pose_valid";
    }
    if (!pose_valid_) {
      return "地图坐标提供者报告 valid=false";
    }
    if (current_pose_stamp_.nanoseconds() <= 0) {
      return "当前位姿的 header.stamp 为空";
    }
    if (invalid_age(current_time, current_pose_stamp_, pose_timeout_ms_)) {
      return "当前位姿时间戳异常或已经超时";
    }
    if (invalid_age(current_time, pose_valid_received_time_, valid_timeout_ms_)) {
      return "当前位姿有效标志计时异常或已经超时";
    }
    return "";
  }

  std::string vision_invalid_reason(const rclcpp::Time & current_time) const
  {
    if (!has_vision_state_) {
      return "尚未收到 /k230/fire_state";
    }
    if (!vision_online_) {
      return "K230 视觉链路 online=false";
    }
    if (!vision_found_) {
      return "K230 未找到火源 found=false";
    }
    if (!std::isfinite(vision_off_x_) || !std::isfinite(vision_off_y_)) {
      return "K230 偏差 off_x_m/off_y_m 非有限值";
    }
    if (invalid_age(current_time, vision_state_received_time_, vision_timeout_ms_)) {
      return "K230 视觉状态已经超时";
    }
    return "";
  }

  bool update_control_dt(const rclcpp::Time & current_time, double & dt_sec)
  {
    const double nominal_dt = 1.0 / control_rate_hz_;
    const double maximum_dt = std::max(0.5, 5.0 * nominal_dt);
    dt_sec = nominal_dt;
    if (has_last_control_time_) {
      dt_sec = (current_time - last_control_time_).seconds();
      if (!std::isfinite(dt_sec) || dt_sec <= 0.0 || dt_sec > maximum_dt) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "控制计时异常（dt=%.6f s），本周期输出零速度", dt_sec);
        return false;
      }
    }
    last_control_time_ = current_time;
    has_last_control_time_ = true;
    return true;
  }

  void run_map_control(const rclcpp::Time & current_time, double dt_sec)
  {
    const double error_x = target_x_ - current_x_;
    const double error_y = target_y_ - current_y_;
    const double position_error = std::hypot(error_x, error_y);
    const bool position_holding = position_hold_->update(position_error);

    double command_x = 0.0;
    double command_y = 0.0;
    if (position_holding) {
      x_pid_->reset();
      y_pid_->reset();
    } else {
      const double raw_x = x_pid_->update_error(error_x, dt_sec);
      const double raw_y = y_pid_->update_error(error_y, dt_sec);
      const PlanarCommand limited = apply_planar_speed_limits(
        raw_x, raw_y, error_x, error_y, min_xy_speed_, max_xy_speed_);
      command_x = limited.x;
      command_y = limited.y;
    }

    // 无论加速还是保持/刹停都走同一斜坡限幅：2D 雷达对机体急加速倾角敏感。
    const PlanarCommand ramped = apply_planar_accel_limit(
      last_cmd_x_, last_cmd_y_, command_x, command_y, max_xy_accel_, dt_sec);
    last_cmd_x_ = ramped.x;
    last_cmd_y_ = ramped.y;

    publish_output(
      current_time, ramped.x, ramped.y,
      true, position_holding, false);

    if (print_status_) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "[地图] 位置误差=%.3f m (x=%.3f, y=%.3f)；map速度=(%.3f, %.3f)；到达=%s",
        position_error, error_x, error_y, ramped.x, ramped.y,
        position_holding ? "true" : "false");
    }
  }

  void run_visual_control(const rclcpp::Time & current_time, double dt_sec)
  {
    const double position_error = std::hypot(vision_off_x_, vision_off_y_);
    const bool position_holding = vision_position_hold_->update(position_error);

    double command_forward = 0.0;
    double command_left = 0.0;
    if (position_holding) {
      vision_forward_pid_->reset();
      vision_left_pid_->reset();
    } else {
      const double raw_forward =
        vision_forward_pid_->update_error(vision_off_x_, dt_sec);
      const double raw_left =
        vision_left_pid_->update_error(vision_off_y_, dt_sec);
      const PlanarCommand limited = apply_planar_speed_limits(
        raw_forward, raw_left,
        vision_off_x_, vision_off_y_,
        vision_min_xy_speed_, vision_max_xy_speed_);
      command_forward = limited.x;
      command_left = limited.y;
    }

    const PlanarCommand map_command =
      body_command_to_map(command_forward, command_left, current_yaw_);
    const PlanarCommand ramped = apply_planar_accel_limit(
      last_cmd_x_, last_cmd_y_,
      map_command.x, map_command.y, max_xy_accel_, dt_sec);
    last_cmd_x_ = ramped.x;
    last_cmd_y_ = ramped.y;

    // 视觉阶段不改变机头方向，angular.z 恒为 0。
    publish_output(
      current_time, ramped.x, ramped.y,
      true, position_holding, true);

    if (print_status_) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "[视觉] 机体系偏差：前=%.3f m, 左=%.3f m；map速度=(%.3f, %.3f)；对准=%s",
        vision_off_x_, vision_off_y_, ramped.x, ramped.y,
        position_holding ? "true" : "false");
    }
  }

  void control_timer_callback()
  {
    const rclcpp::Time current_time = now();
    try {
      std::string reason = common_invalid_reason(current_time);
      if (reason.empty() && visual_mode_selected_) {
        reason = vision_invalid_reason(current_time);
      }
      if (!reason.empty()) {
        // 视觉模式失效时绝不回退到旧地图航点；两种模式一律立即零速。
        publish_invalid(current_time, reason);
        return;
      }

      double dt_sec = 0.0;
      if (!update_control_dt(current_time, dt_sec)) {
        publish_invalid(current_time, "控制周期计时异常");
        return;
      }

      if (visual_mode_selected_) {
        run_visual_control(current_time, dt_sec);
      } else {
        run_map_control(current_time, dt_sec);
      }
    } catch (const std::exception & error) {
      // 即使 PID/迟滞计算抛出异常，也必须落回零速而不是让 spin 终止。
      publish_invalid(current_time, std::string("控制计算异常：") + error.what());
    }
  }

  /// 失效保护：立即输出零速度，并丢弃加速度斜坡的历史速度。
  void publish_invalid(const rclcpp::Time & stamp, const std::string & reason)
  {
    reset_controller_state();
    reset_output_speed();
    publish_output(stamp, 0.0, 0.0, false, false, false);
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "控制无效并立即输出零速度：%s", reason.c_str());
  }

  void publish_output(
    const rclcpp::Time & stamp,
    double velocity_x, double velocity_y,
    bool control_valid, bool target_reached, bool visual_control_active)
  {
    geometry_msgs::msg::TwistStamped command;
    command.header.stamp = stamp;
    command.header.frame_id = map_frame_;
    command.twist.linear.x = velocity_x;
    command.twist.linear.y = velocity_y;
    command.twist.linear.z = 0.0;
    command.twist.angular.x = 0.0;
    command.twist.angular.y = 0.0;
    command.twist.angular.z = 0.0;
    cmd_vel_publisher_->publish(command);

    std_msgs::msg::Bool valid_message;
    valid_message.data = control_valid;
    control_valid_publisher_->publish(valid_message);

    std_msgs::msg::Bool reached_message;
    reached_message.data = target_reached;
    target_reached_publisher_->publish(reached_message);

    std_msgs::msg::Bool visual_message;
    visual_message.data = visual_control_active;
    visual_control_active_publisher_->publish(visual_message);
  }

  void reset_controller_state()
  {
    x_pid_->reset();
    y_pid_->reset();
    vision_forward_pid_->reset();
    vision_left_pid_->reset();
    position_hold_->reset();
    vision_position_hold_->reset();
    has_last_control_time_ = false;
  }

  void reset_output_speed()
  {
    last_cmd_x_ = 0.0;
    last_cmd_y_ = 0.0;
  }

  std::string map_frame_;
  double control_rate_hz_{20.0};
  int pose_timeout_ms_{500};
  int valid_timeout_ms_{500};
  int vision_timeout_ms_{500};
  bool print_status_{true};

  double target_x_{0.0};
  double target_y_{0.0};
  double min_xy_speed_{0.0};
  double max_xy_speed_{0.35};
  double max_xy_accel_{0.35};
  double vision_min_xy_speed_{0.0};
  double vision_max_xy_speed_{0.20};

  double current_x_{0.0};
  double current_y_{0.0};
  double current_yaw_{0.0};
  bool has_pose_{false};
  bool has_pose_valid_message_{false};
  bool pose_valid_{false};
  bool has_last_control_time_{false};
  rclcpp::Time current_pose_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time pose_valid_received_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_control_time_{0, 0, RCL_ROS_TIME};
  double last_cmd_x_{0.0};
  double last_cmd_y_{0.0};

  bool has_visual_mode_message_{false};
  bool visual_mode_selected_{false};
  bool has_vision_state_{false};
  bool vision_online_{false};
  bool vision_found_{false};
  double vision_off_x_{0.0};
  double vision_off_y_{0.0};
  rclcpp::Time vision_state_received_time_{0, 0, RCL_ROS_TIME};

  std::unique_ptr<PidAxis> x_pid_;
  std::unique_ptr<PidAxis> y_pid_;
  std::unique_ptr<PidAxis> vision_forward_pid_;
  std::unique_ptr<PidAxis> vision_left_pid_;
  std::unique_ptr<HysteresisHold> position_hold_;
  std::unique_ptr<HysteresisHold> vision_position_hold_;

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr control_valid_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr target_reached_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr visual_control_active_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pose_valid_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr target_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr visual_mode_subscription_;
  rclcpp::Subscription<uav_interfaces::msg::VisionState>::SharedPtr
    vision_state_subscription_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace position_pid_controller

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<position_pid_controller::PositionPidNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(
      rclcpp::get_logger("position_pid_controller"),
      "节点启动或运行失败：%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
