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

// -------------------- 全局参数（与原版保持一致，仅梳理语义） --------------------
double last_steeringangle = 0;
double L, Lfw, Lrv, Lfw_, Vcmd, lfw, lrv, steering, u, v;
double Gas_gain, baseAngle, baseSpeed, Angle_gain_p, Angle_gain_d, goalRadius;
int controller_freq;
bool foundForwardPt = false, goal_received = false, goal_reached = false;
double k_rou;
double vp_max_base, vp_min;
double stop_flag = 0.0;
double nav_flag; // 第二圈开始测试为1，完整为0.0
int mapPathNum = 0;
double slow_final, fast_final;
int stopIdx = 0;
double line_wight = 0.0;
double initbaseSpeed;   // ★ 语义：ΔPWM（相对1500）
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
int two = 1; // 第二圈开始只运行一次

// [SPEED-CONV] 把“绝对PWM/度值” → 驱动期望的 Twist(m/s, z)
static inline geometry_msgs::msg::Twist to_driver_twist(const geometry_msgs::msg::Twist &in_pwm_deg) {
  geometry_msgs::msg::Twist out;
  // 线速度: PWM(中值1500) → m/s ; 线性反解自: pwm = 1500 + v*100
  out.linear.x = (in_pwm_deg.linear.x - 1500.0) / 100.0;
  // 角速度: “度值”(0~180, 90中位) → z系数 ; 由 angle_pwm = 1500 - z*1300 反推
  out.angular.z = (in_pwm_deg.angular.z - 90.0) * (2000.0 / (180.0 * 1300.0));
  return out; // 其它分量保持 0
}

class L1Controller : public rclcpp::Node {
public:
  L1Controller();

private:
  // params
  std::string map_frame_, odom_frame_,base_frame_;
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
  geometry_msgs::msg::Twist cmd_vel_;           // 仅在“绝对PWM/角度(度)”域里用于直接刹停等
  geometry_msgs::msg::Point odom_goal_pos;      // 目标点（odom系）
  nav_msgs::msg::Odometry odom_, encoder_;
  nav_msgs::msg::Path map_path_;
  geometry_msgs::msg::PoseStamped goal_pos_;
  std_msgs::msg::Float64 two_begin_flag_;
  rclcpp::Time current_time_;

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
  int steer_sign_{1};           // +1 or -1
  double last_fw_rel_x_{0.0};   // 车体坐标系 x（前为正）
  double last_fw_rel_y_{0.0};   // 车体坐标系 y（左为正）
};

L1Controller::L1Controller() : Node("zhuizong") {
  // ---- declare params (保持原默认) ----
  this->declare_parameter("L", 0.335);
  this->declare_parameter("Vcmd", 1.0);
  this->declare_parameter("lfw", 0.1675);
  this->declare_parameter("lrv", 10.0);
  this->declare_parameter("Lrv", 10.0);
  this->declare_parameter("nav_flag", 1.0);

  this->declare_parameter("controller_freq", 30);
  this->declare_parameter("Angle_gain_p", -1.0);
  this->declare_parameter("Angle_gain_d", -0.0);
  this->declare_parameter("baseSpeed", 30.0);   // ★ 语义：ΔPWM（例：63=0.63m/s）
  this->declare_parameter("baseAngle", 0.0);
  this->declare_parameter("k_rou", 0.0);
  this->declare_parameter("vp_max_base", 0.0);  // ★ 语义：ΔPWM上限
  this->declare_parameter("vp_min", 0.0);       // ★ 语义：ΔPWM下限
  this->declare_parameter("goalRadius", 1.0);
  this->declare_parameter("Lfw", 0.3);
  this->declare_parameter("slow_final", 0.8);
  this->declare_parameter("fast_final", 1.1);

  this->declare_parameter("Kp_s", 10.0);
  this->declare_parameter("angular_stop", 85);
  this->declare_parameter("speed_stop", 1300);
  this->declare_parameter("steer_sign", 1);

  // frames & topics
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("odom_frame", "odom");
  this->declare_parameter("odom_topic", "/odometry/filtered");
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
  this->get_parameter("steer_sign", steer_sign_);

  // ★ 统一速度语义：全部使用“ΔPWM”
  initbaseSpeed = baseSpeed;            // 例：63 → 0.63m/s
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
  cmd_vel_.linear.x = 1500;     // 用绝对PWM存储（仅用于紧急/刹停场景）
  cmd_vel_.angular.z = 90;      // 用度存储（45~135）

  RCLCPP_INFO(this->get_logger(), "[param] baseSpeed(ΔPWM): %.2f", baseSpeed);
  RCLCPP_INFO(this->get_logger(), "[param] baseAngle: %.2f", baseAngle);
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

void L1Controller::odomCB(const nav_msgs::msg::Odometry::SharedPtr msg) { odom_ = *msg; RCLCPP_INFO_ONCE(this->get_logger(), "[RX] odom(%s) first msg: v=%.3f", msg->header.frame_id.c_str(), msg->twist.twist.linear.x); }
void L1Controller::encoderCB(const nav_msgs::msg::Odometry::SharedPtr msg) { encoder_ = *msg; RCLCPP_INFO_ONCE(this->get_logger(), "[RX] encoder(%s) first msg: v=%.3f", msg->header.frame_id.c_str(), msg->twist.twist.linear.x); }
void L1Controller::stopCB(const std_msgs::msg::Float64::SharedPtr msg) { stop_flag = msg->data; RCLCPP_INFO(this->get_logger(), "stop_flag=%.2f", stop_flag); }
void L1Controller::startNavCB(const std_msgs::msg::Float64::SharedPtr msg) { nav_flag = msg->data; RCLCPP_INFO(this->get_logger(), "nav_flag=%.2f", nav_flag); }
void L1Controller::lineCB(const std_msgs::msg::Float64::SharedPtr msg) { line_wight = msg->data; }

void L1Controller::zoneCB(const std_msgs::msg::Int32::SharedPtr msg) {
  if (msg->data == 2) { tingche = 1; RCLCPP_INFO(this->get_logger(), "Applying brake by zone..."); }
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
    // 使用最新变换，避免“past extrapolation”
    geometry_msgs::msg::PoseStamped g = *goalMsg;
    g.header.stamp = rclcpp::Time(0);
    tf_buffer_->transform(g, odom_goal, odom_frame_, tf2::durationFromSec(1.0));
    odom_goal_pos = odom_goal.pose.position;
    goal_circle_.pose = odom_goal.pose;
    marker_pub_->publish(goal_circle_);
    goal_received = true;
    goal_reached = false;
    RCLCPP_INFO(this->get_logger(), "Goal received via %s and transformed to %s", goal_topic_.c_str(), odom_frame_.c_str());
  } catch (const tf2::TransformException &ex) {
    RCLCPP_ERROR(this->get_logger(), "goal transform: %s", ex.what());
  }
}

void L1Controller::pathCB(const nav_msgs::msg::Path::SharedPtr msg) {
  static nav_msgs::msg::Path last_map_path;
  if (pathCBidx == 0) last_map_path.poses.clear();

  map_path_ = *msg;
  RCLCPP_INFO(this->get_logger(), "[PATH] recv path: %zu poses, frame=%s", (size_t)map_path_.poses.size(), map_path_.header.frame_id.c_str());
  if (map_path_.header.frame_id.empty()) map_path_.header.frame_id = map_frame_;
  for (auto &p : map_path_.poses) if (p.header.frame_id.empty()) p.header.frame_id = map_path_.header.frame_id;

  mapPathNum = static_cast<int>(map_path_.poses.size());
  if (mapPathNum <= 0) {
    map_path_.poses = last_map_path.poses;
  } else {
    last_map_path.poses = map_path_.poses;

    // 末端点当 final goal（兼容不发 /goal_pose 的情况）
    try {
      geometry_msgs::msg::PoseStamped last_map_pose = map_path_.poses.back();
      last_map_pose.header.stamp = rclcpp::Time(0);   // ★ 使用最新TF，避免时间外推
      geometry_msgs::msg::PoseStamped last_odom_pose;
      RCLCPP_INFO(this->get_logger(), "[PATH] try transform last pose map->%s", odom_frame_.c_str());
      tf_buffer_->transform(last_map_pose, last_odom_pose, odom_frame_, tf2::durationFromSec(0.5));
      RCLCPP_INFO(this->get_logger(), "[PATH] transform OK; set goal_received=true");
      odom_goal_pos = last_odom_pose.pose.position;
      goal_circle_.pose = last_odom_pose.pose;
      marker_pub_->publish(goal_circle_);
      goal_received = true;
      goal_reached = false;
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[PATH] transform FAIL (map->%s): %s", odom_frame_.c_str(), ex.what());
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
  double car2goal_dist = getCar2GoalDist();
  bool start_flag = false;

  if (!goal_reached) {
    for (size_t i = 0; i < map_path_.poses.size(); ++i) {
      geometry_msgs::msg::PoseStamped map_pose = map_path_.poses[i];
      map_pose.header.stamp = rclcpp::Time(0);        // ★ 使用最新TF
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
            {
              double dx = forwardPt.x - car_pos.x, dy = forwardPt.y - car_pos.y;
              double dist_wp = std::sqrt(dx*dx + dy*dy);
              RCLCPP_INFO(this->get_logger(), "[PP] dist_to_forward_wp = %.2f m", dist_wp);
            }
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

  if (!foundForwardPt && !goal_reached) {
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
      "[PP] no forward point: Lfw=%.2f car2goal=%.2f pathN=%zu", Lfw, car2goal_dist, map_path_.poses.size());
  }

  // visualize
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

  odom_car2WayPtVec.x = std::cos(car_yaw) * (forwardPt.x - car_pos.x) + std::sin(car_yaw) * (forwardPt.y - car_pos.y);
  odom_car2WayPtVec.y = -std::sin(car_yaw) * (forwardPt.x - car_pos.x) + std::cos(car_yaw) * (forwardPt.y - car_pos.y);
  return odom_car2WayPtVec;
}

double L1Controller::getEta(const geometry_msgs::msg::Pose &carPose) {
  geometry_msgs::msg::Point v = get_odom_car2WayPtVec(carPose);
  last_fw_rel_x_ = v.x;
  last_fw_rel_y_ = v.y;

  return std::atan2(v.y, v.x);
}

double L1Controller::getCar2GoalDist() {
  geometry_msgs::msg::Point car = odom_.pose.pose.position;
  double dx = odom_goal_pos.x - car.x;
  double dy = odom_goal_pos.y - car.y;
  return std::sqrt(dx * dx + dy * dy);
}

double L1Controller::getL1Distance(const double &_Vcmd) {
  (void)_Vcmd;
  return 1.45; // 保持原逻辑
}

double L1Controller::getSteeringAngle(double eta) {
  // 仅修正分母：使用“前瞻距离 L1”，而不是“车到终点距离”
  // 保持你原本的余弦补偿项与角度制输出，其他逻辑不动
  const double L1 = (Lfw > 1e-6) ? Lfw : lfw;  // 优先用参数 Lfw，fallback 到 lfw
  const double y = L * std::sin(eta);
  const double x = (L1 / 2.0) + lfw * std::cos(eta);

  // 数值保护（极端角度时，避免除零/反向）
  double steeringAngle = std::atan2(y, (std::fabs(x) < 1e-6 ? (x >= 0 ? 1e-6 : -1e-6) : x)) * (180.0 / PI);
  return steeringAngle;
}


double L1Controller::isline(double w) {
  if (w == 0.0) return initbaseSpeed; // Δ域
  baseSpeed += (w * 0.5);             // Δ域调整
  return baseSpeed;
}

void L1Controller::goalReachingCB() {
  try {
    geometry_msgs::msg::PoseStamped odom_goal;
    goal_pos_.header.stamp = this->get_clock()->now();
    tf_buffer_->transform(goal_pos_, odom_goal, odom_frame_, tf2::durationFromSec(2.0));
    odom_goal_pos = odom_goal.pose.position;
  } catch (const tf2::TransformException &ex) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[GOAL] transform goal_pos_ map->%s failed (will retry): %s", odom_frame_.c_str(), ex.what());
  }

  if (goal_received) {
    double d = getCar2GoalDist();
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 300, "[PP] dist_to_goal = %.2f m", d);
    if (d < goalRadius) {
      double enc_v = encoder_.twist.twist.linear.x;
      if (enc_v > 0.2) {
        goal_reached = true;
        goal_received = false;
        geometry_msgs::msg::Twist pwm_cmd;  // 绝对PWM
        pwm_cmd.linear.x = 1400;            // 反向刹车
        pwm_cmd.angular.z = cmd_vel_.angular.z; // 保持方向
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

void L1Controller::controlLoopCB() {
  // [HB] 永远先打印一条心跳，便于判断卡在哪个闸门
  RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
    "[HB] nav_flag=%.1f goal_received=%d foundForwardPt=%d goal_reached=%d mapPathNum=%d",
    nav_flag, goal_received?1:0, foundForwardPt?1:0, goal_reached?1:0, mapPathNum);
  if (nav_flag != 1.0) {
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
      "[EARLY] nav_flag!=1 → skip control");
  }
if (nav_flag != 1.0) return;

  if (two == 1) {
    two_begin_flag_.data = 1.0;
    stop_one_pub_->publish(two_begin_flag_);
    two = 0;
  }

  geometry_msgs::msg::Pose carPose = odom_.pose.pose;

  // ---- 统一在 ΔPWM 域计算速度 ----
  double v_delta = baseSpeed;        // 例：63 → 0.63 m/s
  double steer_deg = 90.0;           // 角度域（度）

  if (goal_received) {
    double eta = getEta(carPose);
    if (foundForwardPt && !goal_reached) {
      // 停止线/加速线的速度调整（Δ域）
      if (stop_flag == 1.0 && stopIdx <= 0) { v_delta = slow_final * v_delta; stopIdx++; }
      if (stop_flag == 2.0 && stopIdx <= 0) { v_delta = fast_final * v_delta; stopIdx++; }
      if (stop_flag == 3.0 && stopIdx > 0)  { v_delta = initbaseSpeed; }

      // 方向（度）
      double steer = getSteeringAngle(eta);
      double steer_p = static_cast<double>(steer_sign_) * steer;  // 极性后的“方向角”（度）
      steer_deg = 90 - steer_p * Angle_gain_p - Angle_gain_d * (steer_p - last_steeringangle);
      last_steeringangle = steer_p;
      double steer_cmd = steer_p * (PI / 180.0);     // 转向命令（弧度，已含极性）
      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 200,"[PP] fw_rel (x=%.2f, y=%.2f), steer_cmd=%.3f rad",last_fw_rel_x_, last_fw_rel_y_, steer_cmd);
      if (steer_deg > 135) steer_deg = 135;
      else if (steer_deg < 45) steer_deg = 45;

      // 速度限幅：Δ域
      if (v_delta < vp_min)       v_delta = vp_min;
      if (mapPathNum <= 0)        v_delta = 115;     // 没路径时给个保守 Δ
      if (v_delta > vp_max_base)  v_delta = vp_max_base;
    } else {
      v_delta = 0.0;  // 没有前瞻点或已到达目标
      steer_deg = 90.0;
    }
  } else {
    v_delta = 0.0;    // 未收到目标
    steer_deg = 90.0;
  }

  // ---- ΔPWM → 绝对PWM，一次性完成映射 ----
  geometry_msgs::msg::Twist pwm_cmd;
  pwm_cmd.linear.x  = 1500 + v_delta;  // 绝对PWM
  pwm_cmd.angular.z = steer_deg;       // 度（45~135）

  if (tingche == 0 && traffic_flag) {
    cmd_pub_->publish(to_driver_twist(pwm_cmd));
  } else {
    pwm_cmd.linear.x  = 1500; pwm_cmd.angular.z = 90;
    cmd_pub_->publish(to_driver_twist(pwm_cmd));
  }
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<L1Controller>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
