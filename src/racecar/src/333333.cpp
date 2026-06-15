#include <cmath>
#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <functional>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#include "visualization_msgs/msg/marker.hpp"

#include "tf2/exceptions.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#define PI 3.14159265358979

using std::placeholders::_1;
using namespace std::chrono_literals;

// -------------------- 全局参数 --------------------
double last_steeringangle = 0;
double L, Lfw, Lrv, Lfw_, Vcmd, lfw, lrv, steering, u, v;
double Gas_gain, baseAngle, baseSpeed, Angle_gain_p, Angle_gain_d, goalRadius;
int controller_freq;
bool foundForwardPt = false, goal_received = false, goal_reached = false;
double k_rou;
double vp_max_base, vp_min;
double stop_flag = 0.0;
double nav_flag;
int mapPathNum = 0;
double slow_final, fast_final;
int stopIdx = 0;
double line_wight = 0.0;
double initbaseSpeed;
double obs_flag = 0.0;

double Kp_s = 10.0;
double target_speed = 0.0;
double error = 0.0;
double last_error = 0.0;

int angular_stop = 85;
int speed_stop = 1300;
static int pathCBidx = 0;
bool traffic_flag = true;
double brake_applied_light = 1.0;
int tingche = 0;
int two = 1;

// [SPEED-CONV] 绝对PWM/度值 → 驱动期望Twist(m/s, z)
static inline geometry_msgs::msg::Twist to_driver_twist(const geometry_msgs::msg::Twist &in_pwm_deg) {
  geometry_msgs::msg::Twist out;
  out.linear.x  = (in_pwm_deg.linear.x - 1500.0) / 100.0;
  out.angular.z = (in_pwm_deg.angular.z - 90.0) * (2000.0 / (180.0 * 1300.0));
  return out;
}

class L1Controller : public rclcpp::Node {
public:
  L1Controller();

private:
  // params
  std::string map_frame_, odom_frame_, base_frame_;
  std::string odom_topic_, path_topic_, goal_topic_, cmd_topic_;
  // pubs / subs
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_, encoder_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr final_goal_sub_, line_sub_, stop_sub_, start_nav_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr zone_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr light_sub_, traffic_light_sub_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr stop_one_pub_;

  rclcpp::TimerBase::SharedPtr timer_ctrl_, timer_goal_;

  // tf2
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // state
  visualization_msgs::msg::Marker points_, line_strip_, goal_circle_;
  geometry_msgs::msg::Twist cmd_vel_;           // 仅“绝对PWM/度”
  geometry_msgs::msg::Point odom_goal_pos;      // 目标点（odom）
  nav_msgs::msg::Odometry odom_, encoder_;
  nav_msgs::msg::Path map_path_;
  geometry_msgs::msg::PoseStamped goal_pos_;
  std_msgs::msg::Float64 two_begin_flag_;
  rclcpp::Time current_time_;

  // ★ 调试/打印变量（每次控制循环更新）
  geometry_msgs::msg::Point forward_pt_dbg_{};
  bool forward_pt_valid_ = false;
  double eta_rad_dbg_ = 0.0;          // 车体→前瞻点误差角（弧度）
  double eta_deg_dbg_ = 0.0;          // 误差角（度）
  double steering_deg_geom_dbg_ = 0.0;// 几何目标转角（度）
  double steer_deg_cmd_dbg_ = 90.0;   // 舵机目标角（度）
  double v_delta_dbg_ = 0.0;          // 速度ΔPWM
  double pwm_linear_dbg_ = 1500.0;    // 绝对PWM线速度
  double pwm_angle_deg_dbg_ = 90.0;   // 绝对角度（度）
  double dist_forward_wp_dbg_ = 0.0;    // 车到前瞻点的距离（m）

  // callbacks
  void odomCB(const nav_msgs::msg::Odometry::SharedPtr msg);
  void encoderCB(const nav_msgs::msg::Odometry::SharedPtr msg);
  void pathCB(const nav_msgs::msg::Path::SharedPtr msg);
  void goalCB(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void stopCB(const std_msgs::msg::Float64::SharedPtr msg);
  void startNavCB(const std_msgs::msg::Float64::SharedPtr msg);
  void lineCB(const std_msgs::msg::Float64::SharedPtr msg);
  void zoneCB(const std_msgs::msg::Int32::SharedPtr msg);
  void lightCB(const std_msgs::msg::String::SharedPtr msg);
  void stopbackCB(const std_msgs::msg::Float64::SharedPtr msg);

  void controlLoopCB();
  void goalReachingCB();

  // helpers
  void initMarkers();
  double getYawFromPose(const geometry_msgs::msg::Pose &carPose);
  bool isForwardWayPt(const geometry_msgs::msg::Point &wayPt, const geometry_msgs::msg::Pose &carPose);
  bool isWayPtAwayFromLfwDist(const geometry_msgs::msg::Point &wayPt, const geometry_msgs::msg::Point &car_pos);
  geometry_msgs::msg::Point get_odom_car2WayPtVec(const geometry_msgs::msg::Pose &carPose);
  double getEta(const geometry_msgs::msg::Pose &carPose);
  double getCar2GoalDist();
  double getL1Distance(const double &_Vcmd);
  double getSteeringAngle(double eta);
  double isline(double line_w);
  bool getBasePoseInOdom(geometry_msgs::msg::Pose &out_pose);

  // ★ 打印调试信息（高频）
  void printRealtimeDebug();
};

L1Controller::L1Controller() : Node("zhuizong") {
  // ---- declare params ----
  this->declare_parameter("L", 0.335);
  this->declare_parameter("Vcmd", 1.0);
  this->declare_parameter("lfw", 0.1675);
  this->declare_parameter("lrv", 10.0);
  this->declare_parameter("Lrv", 10.0);
  this->declare_parameter("nav_flag", 1.0);

  this->declare_parameter("controller_freq", 30);
  this->declare_parameter("Angle_gain_p", -1.0);
  this->declare_parameter("Angle_gain_d", -0.0);
  this->declare_parameter("baseSpeed", 30.0);   // ΔPWM（例：63=0.63m/s）
  this->declare_parameter("baseAngle", 0.0);
  this->declare_parameter("k_rou", 0.0);
  this->declare_parameter("vp_max_base", 0.0);  // ΔPWM上限
  this->declare_parameter("vp_min", 0.0);       // ΔPWM下限
  this->declare_parameter("goalRadius", 1.0);
  this->declare_parameter("Lfw", 0.3);
  this->declare_parameter("slow_final", 0.8);
  this->declare_parameter("fast_final", 1.1);

  this->declare_parameter("Kp_s", 10.0);
  this->declare_parameter("angular_stop", 85);
  this->declare_parameter("speed_stop", 1300);

  // frames & topics
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("odom_frame", "odom");
  this->declare_parameter("odom_topic", "/odom_combined");
  this->declare_parameter("base_frame", "base_footprint");
  this->declare_parameter("path_topic", "/pure_pursuit_path");
  this->declare_parameter("goal_topic", "/goal_pose");
  this->declare_parameter("cmd_topic", "/car_cmd_vel");

  // get params
  this->get_parameter("L", L);
  this->get_parameter("Vcmd", Vcmd);
  this->get_parameter("lfw", lfw);
  this->get_parameter("lrv", lrv);
  this->get_parameter("Lrv", Lrv);
  this->get_parameter("nav_flag", nav_flag);

  this->get_parameter("controller_freq", controller_freq);
  this->get_parameter("Angle_gain_p", Angle_gain_p);
  this->get_parameter("Angle_gain_d", Angle_gain_d);
  this->get_parameter("baseSpeed", baseSpeed);
  this->get_parameter("baseAngle", baseAngle);
  this->get_parameter("k_rou", k_rou);
  this->get_parameter("vp_max_base", vp_max_base);
  this->get_parameter("vp_min", vp_min);
  this->get_parameter("goalRadius", goalRadius);
  this->get_parameter("Lfw", Lfw);
  this->get_parameter("slow_final", slow_final);
  this->get_parameter("fast_final", fast_final);

  this->get_parameter("Kp_s", Kp_s);
  this->get_parameter("angular_stop", angular_stop);
  this->get_parameter("speed_stop", speed_stop);

  this->get_parameter("map_frame", map_frame_);
  this->get_parameter("odom_frame", odom_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("odom_topic", odom_topic_);
  this->get_parameter("path_topic", path_topic_);
  this->get_parameter("goal_topic", goal_topic_);
  this->get_parameter("cmd_topic", cmd_topic_);

  initbaseSpeed = baseSpeed;
  current_time_ = this->get_clock()->now();

  // tf2
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // pubs
  cmd_pub_    = this->create_publisher<geometry_msgs::msg::Twist>(cmd_topic_, 1);
  marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("car_path", 10);
  stop_one_pub_ = this->create_publisher<std_msgs::msg::Float64>("/StopOne", 1);

  // subs
  odom_sub_    = this->create_subscription<nav_msgs::msg::Odometry>(odom_topic_, 1, std::bind(&L1Controller::odomCB, this, _1));
  path_sub_    = this->create_subscription<nav_msgs::msg::Path>(path_topic_, 1, std::bind(&L1Controller::pathCB, this, _1));
  goal_sub_    = this->create_subscription<geometry_msgs::msg::PoseStamped>(goal_topic_, 10, std::bind(&L1Controller::goalCB, this, _1));
  encoder_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("/encoder", 1, std::bind(&L1Controller::encoderCB, this, _1));
  final_goal_sub_ = this->create_subscription<std_msgs::msg::Float64>("/arrfinal", 1, std::bind(&L1Controller::stopCB, this, _1));
  zone_sub_ = this->create_subscription<std_msgs::msg::Int32>("/zone_topic", 10, std::bind(&L1Controller::zoneCB, this, _1));
  light_sub_ = this->create_subscription<std_msgs::msg::String>("/light", 10, std::bind(&L1Controller::lightCB, this, _1));
  traffic_light_sub_ = this->create_subscription<std_msgs::msg::String>("/light", 1, std::bind(&L1Controller::lightCB, this, _1));
  stop_sub_ = this->create_subscription<std_msgs::msg::Float64>("/goal_stop", 10, std::bind(&L1Controller::stopbackCB, this, _1));
  line_sub_ = this->create_subscription<std_msgs::msg::Float64>("/line_wight", 1, std::bind(&L1Controller::lineCB, this, _1));
  start_nav_sub_ = this->create_subscription<std_msgs::msg::Float64>("/StartNav", 1, std::bind(&L1Controller::startNavCB, this, _1));

  // timers
  auto dt1 = std::chrono::duration<double>(1.0 / static_cast<double>(controller_freq));
  auto dt2 = std::chrono::duration<double>(0.5 / static_cast<double>(controller_freq));
  timer_ctrl_ = this->create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(dt1), std::bind(&L1Controller::controlLoopCB, this));
  timer_goal_ = this->create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(dt2), std::bind(&L1Controller::goalReachingCB, this));

  // markers
  initMarkers();

  // defaults
  cmd_vel_.linear.x = 1500;
  cmd_vel_.angular.z = 90;

  RCLCPP_INFO(this->get_logger(), "[param] baseSpeed(ΔPWM): %.2f", baseSpeed);
  RCLCPP_INFO(this->get_logger(), "[param] Lfw: %.2f", Lfw);
  RCLCPP_INFO(this->get_logger(), "[topic] path_topic: %s", path_topic_.c_str());
}

void L1Controller::initMarkers() {
  points_.header.frame_id = line_strip_.header.frame_id = goal_circle_.header.frame_id = odom_frame_;
  points_.ns = line_strip_.ns = goal_circle_.ns = "Markers";
  points_.action = line_strip_.action = goal_circle_.action = visualization_msgs::msg::Marker::ADD;
  points_.pose.orientation.w = line_strip_.pose.orientation.w = goal_circle_.pose.orientation.w = 1.0;
  points_.id = 0; line_strip_.id = 1; goal_circle_.id = 2;
  points_.type = visualization_msgs::msg::Marker::POINTS;
  line_strip_.type = visualization_msgs::msg::Marker::LINE_STRIP;
  goal_circle_.type = visualization_msgs::msg::Marker::CYLINDER;

  points_.scale.x = 0.2; points_.scale.y = 0.2;
  line_strip_.scale.x = 0.1;
  goal_circle_.scale.x = goalRadius; goal_circle_.scale.y = goalRadius; goal_circle_.scale.z = 0.1;

  points_.color.g = 1.0f; points_.color.a = 1.0;
  line_strip_.color.b = 1.0; line_strip_.color.a = 1.0;
  goal_circle_.color.r = 1.0; goal_circle_.color.g = 1.0; goal_circle_.color.b = 0.0; goal_circle_.color.a = 0.5;
}

void L1Controller::odomCB(const nav_msgs::msg::Odometry::SharedPtr msg) { odom_ = *msg; }
void L1Controller::encoderCB(const nav_msgs::msg::Odometry::SharedPtr msg) { encoder_ = *msg; }
void L1Controller::stopCB(const std_msgs::msg::Float64::SharedPtr msg) { stop_flag = msg->data; }
void L1Controller::startNavCB(const std_msgs::msg::Float64::SharedPtr msg) { nav_flag = msg->data; }
void L1Controller::lineCB(const std_msgs::msg::Float64::SharedPtr msg) { line_wight = msg->data; }

void L1Controller::zoneCB(const std_msgs::msg::Int32::SharedPtr msg) {
  if (msg->data == 2) { tingche = 1; }
  if (msg->data == 0) { tingche = 0; }
}

void L1Controller::lightCB(const std_msgs::msg::String::SharedPtr msg) {
  if (msg->data == "red" && brake_applied_light == 1.0) {
    brake_applied_light = 2.0;
    rclcpp::Time t0 = this->get_clock()->now();
    while ((this->get_clock()->now() - t0).seconds() <= 3.0) {
      double current_speed = encoder_.twist.twist.linear.x;
      error = current_speed - target_speed;
      double control_output = Kp_s * error;
      cmd_vel_.linear.x = 1500 - control_output;
      if (cmd_vel_.linear.x > 1550) cmd_vel_.linear.x = 1550;
      else if (cmd_vel_.linear.x < 1400) cmd_vel_.linear.x = 1400;
      cmd_pub_->publish(to_driver_twist(cmd_vel_));
      last_error = error;
      rclcpp::sleep_for(10ms);
    }
  } else if (msg->data == "green") {
    traffic_flag = true;
  } else {
    traffic_flag = true;
  }
}

void L1Controller::stopbackCB(const std_msgs::msg::Float64::SharedPtr msg) {
  if (msg->data == 3) {
    rclcpp::Time t0 = this->get_clock()->now();
    while ((this->get_clock()->now() - t0).seconds() <= 3.0) {
      double current_speed = encoder_.twist.twist.linear.x;
      error = current_speed - target_speed;
      double control_output = Kp_s * error;
      cmd_vel_.linear.x = 1500 - control_output;
      if (cmd_vel_.linear.x > 1550) cmd_vel_.linear.x = 1550;
      else if (cmd_vel_.linear.x < speed_stop) cmd_vel_.linear.x = speed_stop;
      cmd_vel_.angular.z = angular_stop;
      cmd_pub_->publish(to_driver_twist(cmd_vel_));
      last_error = error;
      rclcpp::sleep_for(10ms);
    }
  }
}

void L1Controller::goalCB(const geometry_msgs::msg::PoseStamped::SharedPtr goalMsg) {
  try {
    geometry_msgs::msg::PoseStamped odom_goal;
    goal_pos_ = *goalMsg;
    geometry_msgs::msg::PoseStamped g = *goalMsg;
    g.header.stamp = rclcpp::Time(0);
    tf_buffer_->transform(g, odom_goal, odom_frame_, tf2::durationFromSec(1.0));
    odom_goal_pos = odom_goal.pose.position;
    goal_circle_.pose = odom_goal.pose;
    marker_pub_->publish(goal_circle_);
    goal_received = true;
    goal_reached = false;
  } catch (const tf2::TransformException &ex) {
    RCLCPP_ERROR(this->get_logger(), "goal transform: %s", ex.what());
  }
}

void L1Controller::pathCB(const nav_msgs::msg::Path::SharedPtr msg) {
  static nav_msgs::msg::Path last_map_path;
  if (pathCBidx == 0) last_map_path.poses.clear();

  map_path_ = *msg;
  if (map_path_.header.frame_id.empty()) map_path_.header.frame_id = map_frame_;
  for (auto &p : map_path_.poses) if (p.header.frame_id.empty()) p.header.frame_id = map_path_.header.frame_id;

  mapPathNum = static_cast<int>(map_path_.poses.size());
  if (mapPathNum <= 0) {
    map_path_.poses = last_map_path.poses;
  } else {
    last_map_path.poses = map_path_.poses;

    try {
      geometry_msgs::msg::PoseStamped last_map_pose = map_path_.poses.back();
      last_map_pose.header.stamp = rclcpp::Time(0);
      geometry_msgs::msg::PoseStamped last_odom_pose;
      tf_buffer_->transform(last_map_pose, last_odom_pose, odom_frame_, tf2::durationFromSec(0.5));
      odom_goal_pos = last_odom_pose.pose.position;
      goal_circle_.pose = last_odom_pose.pose;
      marker_pub_->publish(goal_circle_);
      goal_received = true;
      goal_reached = false;
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN(this->get_logger(), "transform last path pose: %s", ex.what());
    }
  }
  pathCBidx++;
}

double L1Controller::getYawFromPose(const geometry_msgs::msg::Pose &carPose) {
  tf2::Quaternion q(carPose.orientation.x, carPose.orientation.y, carPose.orientation.z, carPose.orientation.w);
  tf2::Matrix3x3 m(q);
  double roll, pitch, yaw; m.getRPY(roll, pitch, yaw);
  return yaw;
}

bool L1Controller::isForwardWayPt(const geometry_msgs::msg::Point &wayPt, const geometry_msgs::msg::Pose &carPose) {
  float car2wayPt_x = wayPt.x - carPose.position.x;
  float car2wayPt_y = wayPt.y - carPose.position.y;
  double car_theta = getYawFromPose(carPose);
  float x_local = std::cos(car_theta) * car2wayPt_x + std::sin(car_theta) * car2wayPt_y;
  return x_local > 0.0;
}

bool L1Controller::isWayPtAwayFromLfwDist(const geometry_msgs::msg::Point &wayPt, const geometry_msgs::msg::Point &car_pos) {
  double dx = wayPt.x - car_pos.x;
  double dy = wayPt.y - car_pos.y;
  double dist = std::sqrt(dx * dx + dy * dy);
  return dist >= Lfw;
}

geometry_msgs::msg::Point L1Controller::get_odom_car2WayPtVec(const geometry_msgs::msg::Pose &carPose) {
  geometry_msgs::msg::Point car_pos = carPose.position;
  double car_yaw = getYawFromPose(carPose);
  geometry_msgs::msg::Point forwardPt;
  geometry_msgs::msg::Point odom_car2WayPtVec;
  foundForwardPt = false;
  bool start_flag = false;
  double car2goal_dist = getCar2GoalDist();

  if (!goal_reached) {
    for (size_t i = 0; i < map_path_.poses.size(); ++i) {
      geometry_msgs::msg::PoseStamped map_pose = map_path_.poses[i];
      map_pose.header.stamp = rclcpp::Time(0);
      geometry_msgs::msg::PoseStamped odom_pose;
      try {
        tf_buffer_->transform(map_pose, odom_pose, odom_frame_, tf2::durationFromSec(1.0));
        geometry_msgs::msg::Point wp = odom_pose.pose.position;
        bool forward = isForwardWayPt(wp, carPose);
        if (forward && !start_flag) start_flag = true;
        if (!start_flag) continue;

        if (forward) {
          bool far_enough = isWayPtAwayFromLfwDist(wp, car_pos);
          if (far_enough) {
            forwardPt = wp;
            foundForwardPt = true;
            break;
          }
        }

        if (car2goal_dist < Lfw) {
          forwardPt = odom_goal_pos;
          foundForwardPt = true;
        }
      } catch (const tf2::TransformException &ex) {
        RCLCPP_ERROR(this->get_logger(), "path transform: %s", ex.what());
      }
    }
  } else {
    forwardPt = odom_goal_pos;
    foundForwardPt = false;
  }

  // 可视化
  points_.points.clear();
  line_strip_.points.clear();
  if (foundForwardPt && !goal_reached) {
    points_.points.push_back(car_pos);
    points_.points.push_back(forwardPt);
    line_strip_.points.push_back(car_pos);
    line_strip_.points.push_back(forwardPt);
  }
  marker_pub_->publish(points_);
  marker_pub_->publish(line_strip_);

  forward_pt_dbg_ = forwardPt;
  forward_pt_valid_ = foundForwardPt && !goal_reached;

// 车→前瞻点 欧氏距离（odom系）
  double dfx = forwardPt.x - car_pos.x;
  double dfy = forwardPt.y - car_pos.y;
  dist_forward_wp_dbg_ = std::sqrt(dfx*dfx + dfy*dfy);


  // 车体系向量
  odom_car2WayPtVec.x = std::cos(car_yaw) * (forwardPt.x - car_pos.x) + std::sin(car_yaw) * (forwardPt.y - car_pos.y);
  odom_car2WayPtVec.y = -std::sin(car_yaw) * (forwardPt.x - car_pos.x) + std::cos(car_yaw) * (forwardPt.y - car_pos.y);
  return odom_car2WayPtVec;
}

double L1Controller::getEta(const geometry_msgs::msg::Pose &carPose) {
  geometry_msgs::msg::Point v = get_odom_car2WayPtVec(carPose);
  return std::atan2(v.y, v.x);
}

double L1Controller::getCar2GoalDist() {
  geometry_msgs::msg::Pose base_pose;
  (void)getBasePoseInOdom(base_pose);
  geometry_msgs::msg::Point car = base_pose.position;
  double dx = odom_goal_pos.x - car.x;
  double dy = odom_goal_pos.y - car.y;
  return std::sqrt(dx * dx + dy * dy);
}

double L1Controller::getL1Distance(const double &_Vcmd) {
  (void)_Vcmd;
  return 1.45;
}

double L1Controller::getSteeringAngle(double eta) {
  const double L1 = (Lfw > 1e-6) ? Lfw : lfw;
  const double y  = L * std::sin(eta);
  const double x  = (L1 / 2.0) + lfw * std::cos(eta);
  double steeringAngle = std::atan2(y, (std::fabs(x) < 1e-6 ? (x >= 0 ? 1e-6 : -1e-6) : x)) * (180.0 / PI);
  return steeringAngle;
}

double L1Controller::isline(double w) {
  if (w == 0.0) return initbaseSpeed;
  baseSpeed += (w * 0.5);
  return baseSpeed;
}

bool L1Controller::getBasePoseInOdom(geometry_msgs::msg::Pose &out_pose) {
  try {
    auto tf = tf_buffer_->lookupTransform(
        odom_frame_, base_frame_, tf2::TimePointZero, tf2::durationFromSec(0.05));
    out_pose.position.x = tf.transform.translation.x;
    out_pose.position.y = tf.transform.translation.y;
    out_pose.position.z = tf.transform.translation.z;
    out_pose.orientation = tf.transform.rotation;
    return true;
  } catch (const tf2::TransformException &ex) {
    out_pose = odom_.pose.pose;
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
      "TF %s->%s failed (%s), fallback to odom_.pose.pose",
      base_frame_.c_str(), odom_frame_.c_str(), ex.what());
    return false;
  }
}

void L1Controller::goalReachingCB() {
  try {
    geometry_msgs::msg::PoseStamped odom_goal;
    goal_pos_.header.stamp = this->get_clock()->now();
    tf_buffer_->transform(goal_pos_, odom_goal, odom_frame_, tf2::durationFromSec(2.0));
    odom_goal_pos = odom_goal.pose.position;
  } catch (const tf2::TransformException &ex) {
    (void)ex;
  }

  if (goal_received) {
    double d = getCar2GoalDist();
    if (d < goalRadius) {
      double enc_v = encoder_.twist.twist.linear.x;
      if (enc_v > 0.2) {
        goal_reached = true;
        goal_received = false;
        geometry_msgs::msg::Twist pwm_cmd;
        pwm_cmd.linear.x = 1400;
        pwm_cmd.angular.z = cmd_vel_.angular.z;
        cmd_pub_->publish(to_driver_twist(pwm_cmd));
      } else {
        geometry_msgs::msg::Twist pwm_cmd;
        pwm_cmd.linear.x = 1500;
        pwm_cmd.angular.z = 90;
        cmd_pub_->publish(to_driver_twist(pwm_cmd));
      }
    } else {
      goal_reached = false;
    }
  }
}

// ★ 高频打印函数（约 20Hz）
void L1Controller::printRealtimeDebug() {
  // 仅在有目标、有前瞻点时打印；你也可以去掉这些判断强制打印
  if (!goal_received) return;

  // 50ms 节流，尽量实时
  RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 50,
  "[PP-RT] fwd_pt(odom)=(%.3f, %.3f) valid=%d | dist=%.2f m | "
  "eta=%.3f rad / %.2f deg | steer_geom=%.2f deg | steer_cmd=%.2f deg | "
  "vΔ=%6.2f | PWM(L,Adeg)=(%.1f, %.1f)",
  forward_pt_dbg_.x, forward_pt_dbg_.y, forward_pt_valid_?1:0,
  dist_forward_wp_dbg_,
  eta_rad_dbg_, eta_deg_dbg_,
  steering_deg_geom_dbg_, steer_deg_cmd_dbg_,
  v_delta_dbg_,
  pwm_linear_dbg_, pwm_angle_deg_dbg_);
}

void L1Controller::controlLoopCB() {
  if (nav_flag != 1.0) {
    printRealtimeDebug(); // 即便暂停控制，也允许打印最近一次数据
    return;
  }

  if (two == 1) {
    two_begin_flag_.data = 1.0;
    stop_one_pub_->publish(two_begin_flag_);
    two = 0;
  }

  geometry_msgs::msg::Pose carPose;
  (void)getBasePoseInOdom(carPose);

  // ---- 速度 ΔPWM ----
  double v_delta = baseSpeed;
  double steer_deg = 90.0;

  if (goal_received) {
    double eta = getEta(carPose);
    eta_rad_dbg_ = eta;
    eta_deg_dbg_ = eta * 180.0 / PI;

    if (foundForwardPt && !goal_reached) {
      if (stop_flag == 1.0 && stopIdx <= 0) { v_delta = slow_final * v_delta; stopIdx++; }
      if (stop_flag == 2.0 && stopIdx <= 0) { v_delta = fast_final * v_delta; stopIdx++; }
      if (stop_flag == 3.0 && stopIdx > 0)  { v_delta = initbaseSpeed; }

      // 几何目标转角
      double steering_geom = getSteeringAngle(eta);
      steering_deg_geom_dbg_ = steering_geom;

      // PD 到舵机角（度）
      steer_deg = 90 - steering_geom * Angle_gain_p
                      - Angle_gain_d * (steering_geom - last_steeringangle);
      last_steeringangle = steering_geom;
      if (steer_deg > 135) steer_deg = 135;
      else if (steer_deg < 45) steer_deg = 45;
      steer_deg_cmd_dbg_ = steer_deg;

      // 速度限幅（Δ域）
      if (v_delta < vp_min)       v_delta = vp_min;
      if (mapPathNum <= 0)        v_delta = 115;
      if (v_delta > vp_max_base)  v_delta = vp_max_base;
    } else {
      v_delta = 0.0;
      steer_deg = 90.0;
      steer_deg_cmd_dbg_ = steer_deg;
    }
  } else {
    v_delta = 0.0;
    steer_deg = 90.0;
    steer_deg_cmd_dbg_ = steer_deg;
  }

  // ---- ΔPWM → 绝对PWM ----
  geometry_msgs::msg::Twist pwm_cmd;
  pwm_cmd.linear.x  = 1500 + v_delta;   // 绝对PWM（线）
  pwm_cmd.angular.z = steer_deg;        // 绝对角度（度）
  v_delta_dbg_ = v_delta;
  pwm_linear_dbg_ = pwm_cmd.linear.x;
  pwm_angle_deg_dbg_ = pwm_cmd.angular.z;

  if (tingche == 0 && traffic_flag) {
    cmd_pub_->publish(to_driver_twist(pwm_cmd));
  } else {
    pwm_cmd.linear.x  = 1500; pwm_cmd.angular.z = 90;
    pwm_linear_dbg_ = pwm_cmd.linear.x;
    pwm_angle_deg_dbg_ = pwm_cmd.angular.z;
    cmd_pub_->publish(to_driver_twist(pwm_cmd));
  }

  // ★ 打印（高频）
  printRealtimeDebug();
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<L1Controller>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
