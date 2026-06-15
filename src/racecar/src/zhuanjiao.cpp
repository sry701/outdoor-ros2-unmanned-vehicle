#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/int32.hpp>
#include <cmath>
#include <string>

class PidControlNode : public rclcpp::Node
{
public:
  PidControlNode() : Node("pid_control")
  {
    // ---- 参数（支持 PWM->SI 的换算）----
    // 运行控制
    run_ = this->declare_parameter<int>("run", 0);

    // PWM 设定（兼容你原逻辑）
    speed_3_pwm_   = this->declare_parameter<int>("speed_3", 1550);
    speed_0_pwm_   = this->declare_parameter<int>("speed_0", 1550);
    angular_3_deg_ = this->declare_parameter<int>("angular_3", 45);
    angular_0_deg_ = this->declare_parameter<int>("angular_0", 90);

    // 车速换算（PWM→m/s）
    // 约定：1500=静止；2000=前进最大；1000=后退最大
    // v = ((pwm-1500)/500) * v_max_fwd 或 v_max_rev（按方向分别标定）
    v_max_fwd_ = this->declare_parameter<double>("v_max_fwd", 3.0);  // 你实测标定
    v_max_rev_ = this->declare_parameter<double>("v_max_rev", 1.5);  // 你实测标定

    // 转向换算（舵机角度 deg → 角速度 rad/s 或“等效方向盘角”）
    // 约定：90 度为中位；90±steer_max_angle_deg 对应 ±steer_max_rad
    steer_max_angle_deg_ = this->declare_parameter<double>("steer_max_angle_deg", 60.0);
    steer_max_rad_       = this->declare_parameter<double>("steer_max_rad", 1.2); // 你实测标定（rad/s）

    // 话题名可配置（默认与你项目栈对齐）
    std::string cmd_topic_si   = this->declare_parameter<std::string>("cmd_topic_si", "/cmd_vel");
    std::string cmd_topic_pwm  = this->declare_parameter<std::string>("cmd_topic_pwm", "/car_cmd_vel_pwm");
    std::string zone_topic     = this->declare_parameter<std::string>("zone_topic", "zone_topic");

    pub_cmd_si_  = this->create_publisher<geometry_msgs::msg::Twist>(cmd_topic_si, 10);
    pub_cmd_pwm_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_topic_pwm, 10);

    sub_zone_ = this->create_subscription<std_msgs::msg::Int32>(
      zone_topic, 10,
      std::bind(&PidControlNode::zoneCallback, this, std::placeholders::_1)
    );

    RCLCPP_INFO(get_logger(), "zhuanjiao enabled.");
  }

  ~PidControlNode() override
  {
    // 退出时“安全停”
    geometry_msgs::msg::Twist pwm_twist, si_twist;
    pwm_twist.linear.x  = 1500.0; // PWM 中位
    pwm_twist.angular.z = 90.0;   // 舵机中位
    si_twist.linear.x   = 0.0;    // m/s
    si_twist.angular.z  = 0.0;    // rad/s
    pub_cmd_pwm_->publish(pwm_twist);
    pub_cmd_si_->publish(si_twist);
  }

private:
  // ---- 区域/状态回调 ----
  void zoneCallback(const std_msgs::msg::Int32::SharedPtr msg)
  {
    if (msg->data == 3) {
      run_ = 1;
    }

    // 选择一组 PWM 输出（与你 ROS1 逻辑等价）
    int speed_pwm   = (run_ == 1) ? speed_3_pwm_   : speed_0_pwm_;
    int steer_deg   = (run_ == 1) ? angular_3_deg_ : angular_0_deg_;

    // 原样发布一份 PWM（兼容旧链路/记录用）
    geometry_msgs::msg::Twist pwm_cmd;
    pwm_cmd.linear.x  = static_cast<double>(speed_pwm);
    pwm_cmd.angular.z = static_cast<double>(steer_deg);
    pub_cmd_pwm_->publish(pwm_cmd);

    // 同时发布 SI 单位到 /cmd_vel（真实速度/角速度）
    geometry_msgs::msg::Twist si_cmd;
    si_cmd.linear.x  = pwmToMps(speed_pwm);
    si_cmd.angular.z = steerDegToRadPerSec(steer_deg);
    pub_cmd_si_->publish(si_cmd);

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "run=%d | PWM: v=%d, steer=%d | SI: v=%.3f m/s, w=%.3f rad/s",
      run_, speed_pwm, steer_deg, si_cmd.linear.x, si_cmd.angular.z
    );
  }

  // ---- 换算函数 ----
  double pwmToMps(int pwm) const
  {
    // 中位死区：近似 1495~1505 认为 0
    if (std::abs(pwm - 1500) <= 5) return 0.0;

    if (pwm > 1500) {
      double ratio = static_cast<double>(pwm - 1500) / 500.0; // 0~1
      return ratio * v_max_fwd_;
    } else {
      double ratio = static_cast<double>(1500 - pwm) / 500.0; // 0~1
      return -ratio * v_max_rev_;
    }
  }

  double steerDegToRadPerSec(int deg) const
  {
    // 将 [90 - steer_max_angle_deg, 90 + steer_max_angle_deg] 线性映射到 [-steer_max_rad, +steer_max_rad]
    double delta = static_cast<double>(deg) - 90.0;
    double sat   = std::max(-steer_max_angle_deg_, std::min(steer_max_angle_deg_, delta));
    return (sat / steer_max_angle_deg_) * steer_max_rad_;
  }

private:
  // 参数/状态
  int run_;
  int speed_3_pwm_, speed_0_pwm_;
  int angular_3_deg_, angular_0_deg_;
  double v_max_fwd_, v_max_rev_;
  double steer_max_angle_deg_, steer_max_rad_;

  // 通信
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_si_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_pwm_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_zone_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PidControlNode>());
  rclcpp::shutdown();
  return 0;
}
