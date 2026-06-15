#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <opencv2/opencv.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>
#include <numeric>

using namespace cv;
using namespace std;
using namespace std::chrono_literals;

class TrackDetectionNode : public rclcpp::Node
{
public:
    TrackDetectionNode() : Node("track_detection")
    {
        // 声明参数
        this->declare_parameter<int>("lower_h", 18);
        this->declare_parameter<int>("lower_s", 70);
        this->declare_parameter<int>("lower_v", 91);
        this->declare_parameter<int>("upper_h", 172);
        this->declare_parameter<int>("upper_s", 193);
        this->declare_parameter<int>("upper_v", 255);

        // 获取参数值
        lower_h = this->get_parameter("lower_h").as_int();
        lower_s = this->get_parameter("lower_s").as_int();
        lower_v = this->get_parameter("lower_v").as_int();
        upper_h = this->get_parameter("upper_h").as_int();
        upper_s = this->get_parameter("upper_s").as_int();
        upper_v = this->get_parameter("upper_v").as_int();

        lower_color = Scalar(lower_h, lower_s, lower_v);
        upper_color = Scalar(upper_h, upper_s, upper_v);

        // 创建发布者
        xunxian_pub = this->create_publisher<std_msgs::msg::Float64>("/xunxian_mid", 10);
        
        // 初始化摄像头
        cap.open(0);
        if (!cap.isOpened()) {
            RCLCPP_ERROR(this->get_logger(), "Error: Unable to open the camera");
            return;
        }

        cap.set(CAP_PROP_FRAME_WIDTH, 640);
        cap.set(CAP_PROP_FRAME_HEIGHT, 480);
        
        // 创建定时器用于持续处理图像
        timer = this->create_wall_timer(33ms, std::bind(&TrackDetectionNode::processImage, this));
    }

private:
    void processImage()
    {
        Mat img_frame;
        cap >> img_frame;
        if (img_frame.empty()) {
            RCLCPP_ERROR(this->get_logger(), "Error: Unable to capture frame");
            return;
        }

        int height = img_frame.rows;
        int width = img_frame.cols;
        img_frame(Range(0, height / 2), Range::all()) = Scalar(0, 0, 0);

        Mat clahe_frame = img_frame;
        Mat binary_frame = colorToBinary(clahe_frame, lower_color, upper_color);
        Mat clean_frame = removeNoise(binary_frame);

        vector<pair<int, int>> midline_points = findTrackMidline(clean_frame);
        double avg_difference = calculateAverageDifference(midline_points, width);

        RCLCPP_INFO(this->get_logger(), "Average Difference: %.2f", avg_difference);

        // 发布消息
        auto msg = std_msgs::msg::Float64();
        msg.data = avg_difference;
        xunxian_pub->publish(msg);
    }

    // 以下图像处理函数保持不变
    Mat applyCLAHE(const Mat& image) {
        Mat lab_image;
        cvtColor(image, lab_image, COLOR_BGR2Lab);

        vector<Mat> lab_planes(3);
        split(lab_image, lab_planes);

        Ptr<CLAHE> clahe = createCLAHE(3.0, Size(8, 8));
        Mat cl;
        clahe->apply(lab_planes[0], cl);

        cl.copyTo(lab_planes[0]);
        Mat merged_image;
        merge(lab_planes, merged_image);
        Mat final_image;
        cvtColor(merged_image, final_image, COLOR_Lab2BGR);

        return final_image;
    }

    Mat adjustBrightnessContrast(const Mat& image, double alpha = 1.0, int beta = 0) {
        Mat adjusted;
        image.convertTo(adjusted, -1, alpha, beta);
        return adjusted;
    }

    Mat colorToBinary(const Mat& image, const Scalar& lower_color, const Scalar& upper_color) {
        Mat blurred, hsv, mask, color_region, gray, binary_image;
        GaussianBlur(image, blurred, Size(7, 7), 0);
        cvtColor(blurred, hsv, COLOR_BGR2HSV);

        inRange(hsv, lower_color, upper_color, mask);

        Mat kernel = getStructuringElement(MORPH_ELLIPSE, Size(7, 7));
        morphologyEx(mask, mask, MORPH_CLOSE, kernel);
        morphologyEx(mask, mask, MORPH_OPEN, kernel);

        bitwise_and(hsv, hsv, color_region, mask);
        cvtColor(color_region, gray, COLOR_BGR2GRAY);
        threshold(gray, binary_image, 0, 255, THRESH_BINARY + THRESH_OTSU);

        return binary_image;
    }

    Mat removeNoise(const Mat& binary_image) {
        Mat kernel = getStructuringElement(MORPH_RECT, Size(7, 7));
        Mat opening, closing;
        morphologyEx(binary_image, opening, MORPH_OPEN, kernel);
        morphologyEx(opening, closing, MORPH_CLOSE, kernel);
        return closing;
    }

    vector<pair<int, int>> findTrackMidline(const Mat& image) {
        int height = image.rows;
        int width = image.cols;
        vector<pair<int, int>> midline_points;
        int image_center = width / 2;

        // 统计左右黄线数量
        int left_count = 0;
        int right_count = 0;
        
        // 分析下半部分图像确定赛道类型
        for (int row = height - 1; row >= height / 2; --row) {
            int left_boundary = -1;
            int right_boundary = -1;

            for (int col = 0; col < width; ++col) {
                if (image.at<uchar>(row, col) == 255) {
                    if (left_boundary == -1) {
                        left_boundary = col;
                    }
                    right_boundary = col;
                }
            }

            if (left_boundary != -1 && right_boundary != -1) {
                // 计算黄线中心位置
                int center = (left_boundary + right_boundary) / 2;
                if (center < image_center) {
                    left_count++;
                } else {
                    right_count++;
                }
            } else if (left_boundary != -1) {
                left_count++;
            } else if (right_boundary != -1) {
                right_count++;
            }
        }

        // 判断赛道类型
        bool has_left = left_count > 5;
        bool has_right = right_count > 5;
        bool is_single_track = (has_left && !has_right) || (!has_left && has_right);

        for (int row = height - 1; row >= 0; --row) {
            int left_boundary = -1;
            int right_boundary = -1;
            int left_most_right = -1;
            int right_most_left = -1;

            // 搜索整个图像宽度来找到左右边界
            for (int col = 0; col < width; ++col) {
                if (image.at<uchar>(row, col) == 255) {
                    if (left_boundary == -1) {
                        left_boundary = col;
                    }
                    right_boundary = col;
                    
                    // 记录左边黄线的最右边位置
                    if (col < image_center && col > left_most_right) {
                        left_most_right = col;
                    }
                    // 记录右边黄线的最左边位置
                    if (col > image_center && (right_most_left == -1 || col < right_most_left)) {
                        right_most_left = col;
                    }
                }
            }

            int midpoint;
            
            // 情况1: 双边黄线
            if (!is_single_track && left_boundary != -1 && right_boundary != -1) {
                midpoint = (left_boundary + right_boundary) / 2;
            }
            // 情况2: 只有左边黄线
            else if (has_left && !has_right) {
                if (left_most_right != -1) {
                    // 在左边黄线最右边位置向右加150像素
                    midpoint = left_most_right + 150;
                    if (midpoint >= width) midpoint = width - 1;
                } else if (left_boundary != -1) {
                    midpoint = left_boundary + 150;
                    if (midpoint >= width) midpoint = width - 1;
                } else {
                    // 使用上一行的中点或图像中心
                    if (!midline_points.empty()) {
                        midpoint = midline_points.back().second;
                    } else {
                        midpoint = image_center;
                    }
                }
            }
            // 情况3: 只有右边黄线
            else if (!has_left && has_right) {
                if (right_most_left != -1) {
                    // 在右边黄线最左边位置向左减150像素
                    midpoint = right_most_left - 150;
                    if (midpoint < 0) midpoint = 0;
                } else if (right_boundary != -1) {
                    midpoint = right_boundary - 150;
                    if (midpoint < 0) midpoint = 0;
                } else {
                    // 使用上一行的中点或图像中心
                    if (!midline_points.empty()) {
                        midpoint = midline_points.back().second;
                    } else {
                        midpoint = image_center;
                    }
                }
            }
            // 情况4: 其他情况（双边但当前行只有单边，或没有检测到）
            else {
                if (left_boundary != -1 && right_boundary != -1) {
                    midpoint = (left_boundary + right_boundary) / 2;
                } else if (left_boundary != -1) {
                    midpoint = left_boundary + 150;
                    if (midpoint >= width) midpoint = width - 1;
                } else if (right_boundary != -1) {
                    midpoint = right_boundary - 150;
                    if (midpoint < 0) midpoint = 0;
                } else {
                    // 使用上一行的中点或图像中心
                    if (!midline_points.empty()) {
                        midpoint = midline_points.back().second;
                    } else {
                        midpoint = image_center;
                    }
                }
            }

            midline_points.push_back(make_pair(row, midpoint));
        }

        return midline_points;
    }

    double calculateAverageDifference(const vector<pair<int, int>>& midline_points, int image_width) {
        vector<int> differences;
        int screen_midpoint = image_width / 2;

        for (const auto& point : midline_points) {
            int difference = screen_midpoint - point.second;
            differences.push_back(difference);
        }

        double average_difference = (differences.empty()) ? 0 : std::accumulate(differences.begin(), differences.end(), 0.0) / differences.size();
        return average_difference;
    }

    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr xunxian_pub;
    VideoCapture cap;
    rclcpp::TimerBase::SharedPtr timer;
    int lower_h, lower_s, lower_v, upper_h, upper_s, upper_v;
    Scalar lower_color, upper_color;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TrackDetectionNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}