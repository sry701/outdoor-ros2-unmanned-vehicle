// laser_go_ros2.cpp  —— ROS2 版
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include "Control.h"
#include <cmath>
#include <chrono>
#include <string>

#define FREQ 1440
#define PI_2 1.57

// —— 全局（保持你原来的变量命名与语义）——
double Kp_s = 0.5;

double target_speed = 0.0;
double error = 0.0;
double last_error = 0.0;
double derivative = 0.0;

int speed = 1500;            // 直行“油门/PWM”基值（自定义标度）
int low;                     // 急弯降速量
int tingche = 0;             // 停车标志
int stop_angle;              // 预留
int run;                     // 使能（1=允许行驶）

double rate_p[10] = {0.8, 2.2, 0.8, 0, 0, 0, 0, 0, 0, 0};
double max_right_dis = 1.5;
bool   map_data = true;

struct Point_polar { double range; double theta; };
struct Point_rectangular { double x; double y; };

Control::PID pid;

// 极→直角坐标（约定 y 前进、x 左右）
inline void cal_point(double theta, double range, double &x, double &y) {
  x = range * std::sin(theta);
  y = range * std::cos(theta);
}

// PWM(1500中位) → m/s   例：1550 → 0.50 m/s
inline double pwm_to_mps(int pwm) {
  return (pwm - 1500) / 100.0;
}

// “度值”(0~180, 90中位) → rad/s
// 推导自 driver 的公式：steer_pwm = 1500 - z*1300，与 teleop 度值等效
inline double deg_to_rads_from_servo(double deg) {
  return (deg - 90.0) * (2000.0 / (180.0 * 1300.0));
}

class PubAndSub : public rclcpp::Node {
public:
  PubAndSub() : Node("laser_go") {
    // —— 声明并读取参数（等价于 ROS1 的 ~names）——
    this->declare_parameter<int>("speed", 1500);
    this->declare_parameter<int>("low", 5);
    this->declare_parameter<double>("kp", 0.88);
    this->declare_parameter<double>("ki", 0.0);
    this->declare_parameter<double>("kd", 1.2);
    this->declare_parameter<double>("Kp_s", 0.0);
    this->declare_parameter<double>("max_right_dis", 1.5);
    this->declare_parameter<std::string>("topic", std::string("/car_cmd_vel"));
    this->declare_parameter<double>("rate1", 0.8);
    this->declare_parameter<double>("rate2", 2.2);
    this->declare_parameter<double>("rate3", 0.8);
    this->declare_parameter<int>("run", 0);
    this->declare_parameter<int>("stop_angle", 85);

    // === 新增：zone4 参数（固定左转角度与弯中速度） ===
    this->declare_parameter<int>("zone4_turn_deg", 120);   // 0~180, 中位90；左转>90
    this->declare_parameter<int>("zone4_speed_pwm", 1520); // 弯中速度（PWM）

    // 取参到全局/成员
    speed          = this->get_parameter("speed").as_int();
    low            = this->get_parameter("low").as_int();
    pid.kp         = this->get_parameter("kp").as_double();
    pid.ki         = this->get_parameter("ki").as_double();
    pid.kd         = this->get_parameter("kd").as_double();
    Kp_s           = this->get_parameter("Kp_s").as_double();
    max_right_dis  = this->get_parameter("max_right_dis").as_double();
    topic_         = this->get_parameter("topic").as_string();
    rate_p[0]      = this->get_parameter("rate1").as_double();
    rate_p[1]      = this->get_parameter("rate2").as_double();
    rate_p[2]      = this->get_parameter("rate3").as_double();
    run            = this->get_parameter("run").as_int();
    stop_angle     = this->get_parameter("stop_angle").as_int();

    // 读取新增 zone4 参数
    zone4_turn_deg_  = this->get_parameter("zone4_turn_deg").as_int();
    zone4_speed_pwm_ = this->get_parameter("zone4_speed_pwm").as_int();

    // —— Publisher ——（控制输出 & 地图触发）
    pub_cmd_ = this->create_publisher<geometry_msgs::msg::Twist>(topic_, 5);
    pub_map_ = this->create_publisher<std_msgs::msg::Float64>("/map_sco", 100);

    // —— Subscribers ——（注意 QoS：雷达用 SensorDataQoS 更稳）
    sub_scan_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      std::bind(&PubAndSub::scanCallback, this, std::placeholders::_1));

    sub_zone_ = this->create_subscription<std_msgs::msg::Int32>(
      "zone_topic", 10,
      std::bind(&PubAndSub::zoneCallback, this, std::placeholders::_1));

    sub_light_ = this->create_subscription<std_msgs::msg::String>(
      "/light", 10,
      std::bind(&PubAndSub::lightCallback, this, std::placeholders::_1));

    sub_encoder_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/encoder", 10,
      std::bind(&PubAndSub::encoderCallback, this, std::placeholders::_1));

    sub_stop_one_ = this->create_subscription<std_msgs::msg::Float64>(
      "/StopOne", 10,
      std::bind(&PubAndSub::stopOneCallback, this, std::placeholders::_1));

    pid.Init();  // 你的 PID 初始化
    RCLCPP_INFO(this->get_logger(), "laser_go (ROS2) node started.");
  }

private:
  // —— Callbacks ——
  void encoderCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    encoder_ = *msg;
  }

  void stopOneCallback(const std_msgs::msg::Float64::SharedPtr /*msg*/) {
    run = 0;
  }

  void lightCallback(const std_msgs::msg::String::SharedPtr msg) {
    if (msg->data == "red" && brake_applied_light_ == 1.0) {
      brake_applied_light_ = 2.0;
      brake_start_time_ = this->now();
      RCLCPP_INFO(this->get_logger(), "Applying brake... (traffic light)");

      if (map_data) {
        std_msgs::msg::Float64 flag;
        flag.data = 1.0;
        pub_map_->publish(flag);
        map_data = false;
      }

      while ((this->now() - brake_start_time_) <= rclcpp::Duration::from_seconds(3.0)) {
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x  = 0.0;   // 直接停车（安全）
        cmd.angular.z = 0.0;
        pub_cmd_->publish(cmd);
        last_error = error;
        rclcpp::sleep_for(std::chrono::milliseconds(10));
      }
    }
  }

  void zoneCallback(const std_msgs::msg::Int32::SharedPtr msg) {
    // === 新增：zone4 模式开关 ===
    if (msg->data == 4) {
      if (!in_zone4_) {
        in_zone4_ = true;
        RCLCPP_INFO(this->get_logger(), "[zone4] 固定角度左转模式 ON");
      }
      return; // 收到4保留模式，不影响其它标志
    } else if (in_zone4_ && msg->data != 4) {
      in_zone4_ = false;
      RCLCPP_INFO(this->get_logger(), "[zone4] 固定角度左转模式 OFF");
      // 不 return，继续走你原有的 1/0/2 逻辑
    }

    if (msg->data == 2 && brake_applied_ == 1.0) {
      brake_applied_ = 2.0;
      brake_start_time_ = this->now();
      RCLCPP_INFO(this->get_logger(), "Applying brake... (zone)");
      tingche = 1;

      if (map_data) {
        std_msgs::msg::Float64 flag;
        flag.data = 1.0;
        pub_map_->publish(flag);
        map_data = false;
      }
    }
    if (msg->data == 1) {
      run = 1;
      tingche = 0;
    }
    if (msg->data == 0) {
      tingche = 0;
    }
  }

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr laser) {
    // === 新增：zone4 优先级最高，固定左转直到退出 ===
    if (in_zone4_) {
      if (run == 1 && tingche == 0) {
        const double v_ms   = pwm_to_mps(zone4_speed_pwm_);
        const double z_rads = deg_to_rads_from_servo(static_cast<double>(zone4_turn_deg_));
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x  = v_ms;
        cmd.angular.z = z_rads;
        pub_cmd_->publish(cmd);
      }
      return; // 直接返回，屏蔽常规激光跟随
    }

    int i=0, j=0, k=0;
    double theta=0, tmp_x=0, tmp_y=0, angle=0;
    double rate_sum = 0.0, error_sum = 0.0;

    Point_rectangular red_p[30]  = {};
    Point_rectangular blue_p[30] = {};

    // —— 候选点检测（保持原逻辑）——
    for (i = 1; i < FREQ - 9 && i < static_cast<int>(laser->ranges.size()) - 9; ++i) {
      if (laser->ranges[i - 1] - laser->ranges[i] >= 2.0 &&
          laser->ranges[i] < 2.0 &&
          laser->ranges[i] > 0.0 &&
          laser->ranges[i - 1] - laser->ranges[i + 1] >= 2.0)
      {
        int continue_ranges = 0;
        bool continue_detect = false;

        for (int idx = 1; idx < 10; ++idx) {
          if (std::abs(laser->ranges[i] - laser->ranges[i + idx]) < 0.2) {
            if (++continue_ranges >= 6) { // 连续性阈值
              continue_detect = true;
              break;
            }
          }
        }

        if (continue_detect) {
          theta = i * laser->angle_increment + laser->angle_min;
          cal_point(theta, laser->ranges[i], tmp_x, tmp_y);

          if ((tmp_x <= 1.5 && tmp_x >= -max_right_dis) &&
               tmp_y < 2 && tmp_y > -0.2 && tmp_y != 0)
          {
            if (tmp_x > 0) {
              if (laser->ranges[i] < 2 && j < 30) {
                red_p[j].x = tmp_x;  red_p[j].y = tmp_y;  j++;
              }
            } else {
              if (k < 30) {
                blue_p[k].x = tmp_x; blue_p[k].y = tmp_y; k++;
              }
            }
          }
        }
      }
    }

    // —— 两侧数量/连续段对齐（保持原逻辑）——
    if (k >= j) {
      int m = 100;
      for (int t = 1; t < k; ++t) {
        double dx = blue_p[t-1].x - blue_p[t].x;
        double dy = blue_p[t-1].y - blue_p[t].y;
        if (std::sqrt(dx*dx + dy*dy) > 1.4) { m = t; break; }
      }
      if (m != 100) {
        for (int t = j - 1; t >= 0; --t) red_p[t + k - m] = red_p[t];
        for (int t = 0; t < k - m; ++t)  red_p[t] = blue_p[m + t];
        j += (k - m);
        k  = m;
      }
    } else {
      int m = 100;
      for (int t = j - 2; t >= 0; --t) {
        double dx = red_p[t].x - red_p[t+1].x;
        double dy = red_p[t].y - red_p[t+1].y;
        if (std::sqrt(dx*dx + dy*dy) > 1.4) m = t;
      }
      if (m != 100) {
        for (int t = 0; t < m + 1; ++t) blue_p[k + t] = red_p[t];
        for (int t = 0; t < j - m - 1; ++t) red_p[t] = red_p[t + m + 1];
        j -= (m + 1);
        k += (m + 1);
      }
    }

    // —— 标准化数量（≤3 & 两侧尽量等量）——
    if (j > 3) { for (int t = 0; t < 3; ++t) red_p[t] = red_p[t+1]; j = 3; }
    if (k > 3) { k = 3; }

    if (j > k && k != 0) {
      if (k == 1) {
        if (j > 2) { for (int t = 0; t < 2; ++t) red_p[t] = red_p[t+1]; j = 2; }
        blue_p[1] = blue_p[0]; k = 2;
      } else if (k == 2) {
        blue_p[2] = blue_p[1]; k = 3;
      }
    } else if (k > j && j != 0) {
      if (j == 1) { red_p[1] = red_p[0]; j = 2; k = 2; }
      else if (j == 2) { red_p[2] = red_p[1]; red_p[1] = red_p[0]; j = 3; }
    }

    // —— 计算横向误差（加权）——
    rate_sum = 0.0; 
    error_sum = 0.0;
    if (j > 0 && k > 0) {
      Point_rectangular* p_red = &red_p[j - 1];
      int cnt = (j < k) ? j : k;
      for (int t = 0; t < cnt; ++t) {
        error_sum += (blue_p[t].x + p_red->x) * rate_p[t];
        rate_sum  += rate_p[t];
        --p_red;
      }
      if (rate_sum > 0) error = (error_sum / rate_sum) * 53.33;
    } else {
      error = 0.0;
    }

    // —— PID & 发布控制（保持原有逻辑）——
    angle = pid.PIDPositional(error);

    double deg = 84.0 + angle;
    if (deg > 180.0) deg = 180.0;
    if (deg <   0.0) deg =   0.0;

    int speed_pwm = speed;
    if (std::abs(angle) >= 20) speed_pwm -= low;  // 急弯降速沿用原条件
    double v_ms = pwm_to_mps(speed_pwm);
    double z_rads = deg_to_rads_from_servo(deg);

    if (run == 1 && tingche == 0) {
      geometry_msgs::msg::Twist cmd;
      cmd.linear.x  = v_ms;     // m/s
      cmd.angular.z = z_rads;   // rad/s
      pub_cmd_->publish(cmd);
    }

    if (tingche == 1) {
      geometry_msgs::msg::Twist cmd;
      cmd.linear.x  = 0.0;
      cmd.angular.z = 0.0;
      pub_cmd_->publish(cmd);
    }
  }

private:
  // —— members ——
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr    pub_map_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr        sub_zone_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr       sub_light_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr     sub_encoder_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr      sub_stop_one_;

  std::string topic_;
  nav_msgs::msg::Odometry encoder_;

  double brake_applied_       = 1.0;
  double brake_applied_light_ = 1.0;
  rclcpp::Time brake_start_time_;

  // === 新增：zone4 状态与参数 ===
  bool in_zone4_ = false;
  int  zone4_turn_deg_  = 120;
  int  zone4_speed_pwm_ = 1520;
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PubAndSub>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
