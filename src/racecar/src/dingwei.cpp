#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2/time.h>

#include <chrono>
#include <thread>
#include <vector>
#include <cmath>
#include <sstream>

using namespace std::chrono_literals;

struct TargetZone {
  double x_min;  // 左下 x
  double y_min;  // 左下 y
  double x_max;  // 右上 x
  double y_max;  // 右上 y
  int topic_value;
};

class PositionBasedPublisher : public rclcpp::Node {
public:
  PositionBasedPublisher()
  : rclcpp::Node("position_based_publisher"),
    published_to_second_zone_(false)
  {
    RCLCPP_INFO(get_logger(), "位置话题发布节点（ROS 2）启动");

    // ---------------- 参数声明（可被 launch 覆盖）----------------
    // 区域 1
    declare_parameter<double>("x1_min", 1.0);
    declare_parameter<double>("y1_min", 1.0);
    declare_parameter<double>("x1_max", 3.0);
    declare_parameter<double>("y1_max", 4.0);
    // 区域 2
    declare_parameter<double>("x2_min", -8.0);
    declare_parameter<double>("y2_min", -1.0);
    declare_parameter<double>("x2_max", -6.0);
    declare_parameter<double>("y2_max", 1.0);
    // 区域 3（常规左下/右上）
    declare_parameter<double>("x3_min", -3.0);
    declare_parameter<double>("y3_min",  0.0);
    declare_parameter<double>("x3_max",  3.0);
    declare_parameter<double>("y3_max",  2.0);
    // 区域 4（直角弯：默认给你包住入/出弯两点的外扩框）
    // 入弯(-9.9, 5.0) 与 出弯(-11.8, 4.0) 各向外扩 ~0.3~0.4m
    declare_parameter<double>("x4_min", -12.2);
    declare_parameter<double>("y4_min",   3.6);
    declare_parameter<double>("x4_max",  -9.5);
    declare_parameter<double>("y4_max",   5.4);

    // TF 帧名（可选参数）
    declare_parameter<std::string>("map_frame", "map");
    declare_parameter<std::string>("base_frame", "base_link");

    // 读取参数
    get_parameter("x1_min", x1_min_); get_parameter("y1_min", y1_min_);
    get_parameter("x1_max", x1_max_); get_parameter("y1_max", y1_max_);
    get_parameter("x2_min", x2_min_); get_parameter("y2_min", y2_min_);
    get_parameter("x2_max", x2_max_); get_parameter("y2_max", y2_max_);
    get_parameter("x3_min", x3_min_); get_parameter("y3_min", y3_min_);
    get_parameter("x3_max", x3_max_); get_parameter("y3_max", y3_max_);
    get_parameter("x4_min", x4_min_); get_parameter("y4_min", y4_min_);
    get_parameter("x4_max", x4_max_); get_parameter("y4_max", y4_max_);
    get_parameter("map_frame", map_frame_);
    get_parameter("base_frame", base_frame_);

    // ---------------- Publisher ----------------
    zone_pub_   = create_publisher<std_msgs::msg::Int32>("zone_topic", 10);
    coord_pub_  = create_publisher<std_msgs::msg::String>("car_coordinates", 10);
    map_pub_    = create_publisher<std_msgs::msg::Float64>("/map_sco", 100);
    x_pub_      = create_publisher<std_msgs::msg::Float64>("car_x_coordinate", 10);
    y_pub_      = create_publisher<std_msgs::msg::Float64>("car_y_coordinate", 10);

    // ---------------- TF Listener ----------------
    tf_buffer_   = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // ---------------- 初始化区域 ----------------
    zones_.push_back({x1_min_, y1_min_, x1_max_, y1_max_, 1});
    zones_.push_back({x2_min_, y2_min_, x2_max_, y2_max_, 2});
    zones_.push_back({x3_min_, y3_min_, x3_max_, y3_max_, 3});
    zones_.push_back({x4_min_, y4_min_, x4_max_, y4_max_, 4});  // <== 新增

    // 初次发布 zone=0
    std_msgs::msg::Int32 init;
    init.data = 0;
    zone_pub_->publish(init);

    // ---------------- 10Hz 定时器 ----------------
    timer_ = create_wall_timer(100ms, std::bind(&PositionBasedPublisher::onTimer, this));
  }

private:
  // 定时回调
  void onTimer() {
    // 先尝试拿 TF（map -> base_link）
    geometry_msgs::msg::TransformStamped tf_msg;
    try {
      if (!tf_buffer_->canTransform(map_frame_, base_frame_, tf2::TimePointZero, 100ms)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, 
                             "等待 TF %s -> %s ...", map_frame_.c_str(), base_frame_.c_str());
        return;
      }
      tf_msg = tf_buffer_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN(get_logger(), "TF 获取失败: %s", ex.what());
      return;
    }

    // 计算/发布坐标
    const double car_x = tf_msg.transform.translation.x;
    const double car_y = tf_msg.transform.translation.y;

    {
      std_msgs::msg::String msg;
      std::ostringstream ss;
      ss << "Current Coordinates: (" << car_x << ", " << car_y << ")";
      msg.data = ss.str();
      coord_pub_->publish(msg);
    }

    {
      std_msgs::msg::Float64 x_msg, y_msg;
      x_msg.data = std::round(car_x * 10.0) / 10.0;
      y_msg.data = std::round(car_y * 10.0) / 10.0;
      x_pub_->publish(x_msg);
      y_pub_->publish(y_msg);
      RCLCPP_INFO(get_logger(), "坐标: x=%.3f y=%.3f（发布: x=%.1f y=%.1f）",
                  car_x, car_y, x_msg.data, y_msg.data);
    }

    // 矩形区域判定
    int publish_value = 0;
    bool found_zone = false;
    for (const auto &zone : zones_) {
      if (withinZone(car_x, car_y, zone)) {
        publish_value = zone.topic_value;
        found_zone = true;
        RCLCPP_INFO(get_logger(), "进入目标区域: value=%d (x:%.3f, y:%.3f)", publish_value, car_x, car_y);

        // 区域2：触发一次地图保存（防重复）
        if (publish_value == 2 && !published_to_second_zone_) {
          std_msgs::msg::Float64 save;
          save.data = 1.0;
          map_pub_->publish(save);
          published_to_second_zone_ = true;
          RCLCPP_INFO(get_logger(), "发布 /map_sco=1.0（仅一次）");
        }
        break;
      }
    }
    if (!found_zone) publish_value = 0;

    // 发布 zone_topic
    if (publish_value == 1 || publish_value == 0 || publish_value == 3 || publish_value == 4) {
      std_msgs::msg::Int32 msg;
      msg.data = publish_value;
      zone_pub_->publish(msg);
      RCLCPP_INFO(get_logger(), "zone_topic=%d", publish_value);
    } else if (publish_value == 2) {
      std_msgs::msg::Int32 msg2;
      msg2.data = 2;
      zone_pub_->publish(msg2);
      RCLCPP_INFO(get_logger(), "zone_topic=2，3s 后自动清零");
      std::this_thread::sleep_for(3s);
      msg2.data = 0;
      zone_pub_->publish(msg2);
      std::this_thread::sleep_for(3s);
    }
  }

  static bool withinZone(double x, double y, const TargetZone &z) {
    const double xmin = std::min(z.x_min, z.x_max);
    const double xmax = std::max(z.x_min, z.x_max);
    const double ymin = std::min(z.y_min, z.y_max);
    const double ymax = std::max(z.y_min, z.y_max);
    return (x >= xmin && x <= xmax && y >= ymin && y <= ymax);
  }

private:
  // 参数
  double x1_min_, y1_min_, x1_max_, y1_max_;
  double x2_min_, y2_min_, x2_max_, y2_max_;
  double x3_min_, y3_min_, x3_max_, y3_max_;
  double x4_min_, y4_min_, x4_max_, y4_max_;
  std::string map_frame_, base_frame_;

  // 通信
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr   zone_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr  coord_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr map_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr x_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr y_pub_;

  // TF
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // 状态
  std::vector<TargetZone> zones_;
  bool published_to_second_zone_;

  // 计时器
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PositionBasedPublisher>());
  rclcpp::shutdown();
  return 0;
}
