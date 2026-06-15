#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>

using namespace std::chrono_literals;

class PidControl : public rclcpp::Node
{
public:
    PidControl() : Node("pid_control"), thred_last(0.0)
    {
        // 声明参数
        this->declare_parameter<double>("kp", 10.0);
        this->declare_parameter<double>("kd", 5.0);
        this->declare_parameter<double>("normal_speed", 0.45);    // 真实速度 (m/s)
        this->declare_parameter<double>("slow_speed", 0.4);      // 真实速度 (m/s)
        this->declare_parameter<double>("max_steering_angle", 0.5); // 最大转向角度 (rad)
        this->declare_parameter<int>("run", 0);

        // 获取参数值
        kp = this->get_parameter("kp").as_double();
        kd = this->get_parameter("kd").as_double();
        normal_speed = this->get_parameter("normal_speed").as_double();
        slow_speed = this->get_parameter("slow_speed").as_double();
        max_steering_angle = this->get_parameter("max_steering_angle").as_double();
        run = this->get_parameter("run").as_int();

        RCLCPP_INFO(this->get_logger(), "PID控制节点启动");
        RCLCPP_INFO(this->get_logger(), "参数: kp=%.2f, kd=%.2f", kp, kd);
        RCLCPP_INFO(this->get_logger(), "速度: 正常=%.2f m/s, 慢速=%.2f m/s", normal_speed, slow_speed);
        RCLCPP_INFO(this->get_logger(), "转向: 最大角度=%.2f rad", max_steering_angle);

        // 创建发布者和订阅者
        vel_pub = this->create_publisher<geometry_msgs::msg::Twist>("/car_cmd_vel", 10);
        xunxian_sub = this->create_subscription<std_msgs::msg::Float64>(
            "/xunxian_mid", 10,
            std::bind(&PidControl::xunxian_callback, this, std::placeholders::_1));
        zone_sub = this->create_subscription<std_msgs::msg::Int32>(
            "zone_topic", 10,
            std::bind(&PidControl::zone_callback, this, std::placeholders::_1));
    }

    ~PidControl()
    {
        RCLCPP_INFO(this->get_logger(), "控制节点关闭");
        // 发送停止命令 - 使用真实速度和角度
        auto stop_msg = geometry_msgs::msg::Twist();
        stop_msg.linear.x = 0.0;      // 0 m/s
        stop_msg.angular.z = 0.0;     // 0 rad (直行)
        vel_pub->publish(stop_msg);
    }

private:
    void xunxian_callback(const std_msgs::msg::Float64::SharedPtr msg)
    {
        double thred = msg->data;
        double error = thred;
        
        // PD控制器
        double control_output = kp * error;
        
        // 将控制输出转换为转向角度 (rad)
        // 假设 control_output 的范围需要映射到 [-max_steering_angle, max_steering_angle]
        double steering_angle = control_output * max_steering_angle / 20.0; // 调整比例因子
        
        // 限制转向角度在合理范围内
        cmd_vel.angular.z = std::max(-max_steering_angle, std::min(steering_angle, max_steering_angle));
        thred_last = thred;

        // 简单的线速度控制逻辑 - 使用真实速度
        if (std::abs(cmd_vel.angular.z) >= max_steering_angle * 0.7) {
            // 大角度转向时使用慢速
            cmd_vel.linear.x = slow_speed;  // 真实速度 (m/s)
        } else {
            // 小角度转向时使用正常速度
            cmd_vel.linear.x = normal_speed; // 真实速度 (m/s)
        }

        // 根据run标志决定是否发布控制命令
        if (run == 1) {
            vel_pub->publish(cmd_vel);
            RCLCPP_DEBUG(this->get_logger(), "发布控制命令: 线速度=%.2f m/s, 转向角=%.2f rad", 
                        cmd_vel.linear.x, cmd_vel.angular.z);
        }
    }

    void zone_callback(const std_msgs::msg::Int32::SharedPtr msg)
    {
        if (msg->data == 1) {
            run = 0;
            RCLCPP_INFO(this->get_logger(), "接收到停止信号，设置run=0");
            
            // 立即发送停止命令
            auto stop_msg = geometry_msgs::msg::Twist();
            stop_msg.linear.x = 0.0;
            stop_msg.angular.z = 0.0;
            vel_pub->publish(stop_msg);
        }
    }

    // 发布者和订阅者
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr xunxian_sub;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr zone_sub;

    // 控制变量
    geometry_msgs::msg::Twist cmd_vel;
    double thred_last;
    double kp;
    double kd;
    double normal_speed;       // 真实速度 (m/s)
    double slow_speed;         // 真实速度 (m/s)
    double max_steering_angle; // 最大转向角度 (rad)
    int run;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PidControl>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}