/**
 * @file detect_node.cpp
 * @brief 订阅图像，运行装甲板识别，并发布 ArmorTarget
 */

#include <memory>
#include <string>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "armor_detector/detector/armor_detector.hpp"
#include "armor_detector/msg/armor_target.hpp"
#include "cv_bridge/cv_bridge.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

class DetectNode : public rclcpp::Node {
public:
    DetectNode() : Node("detect_node") {
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
        tf_armor_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

        detector_ = std::make_shared<ArmorDetector>();
        detector_->setTFBuffer(tf_buffer_);
        detector_->setArmorTFBroadcaster(tf_armor_broadcaster_);
        marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/armor/velocity_marker", 10);
        detector_->setMarkerPublisher(marker_pub_);
        target_pub_ = this->create_publisher<armor_detector::msg::ArmorTarget>(
            "/armor/target", 10);

        const std::string default_model =
            ament_index_cpp::get_package_share_directory("armor_detector") +
            "/model/armor_yolo.onnx";
        const std::string model_path = this->declare_parameter<std::string>(
            "model_path", default_model);
        detector_->loadModel(model_path);
        RCLCPP_INFO(this->get_logger(), "加载模型: %s", model_path.c_str());

        image_topic_ = this->declare_parameter<std::string>("image_topic", "/armor/image_raw");
        image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            image_topic_, 10,
            std::bind(&DetectNode::image_callback, this, std::placeholders::_1));

        cv::namedWindow("armor_detector", cv::WINDOW_NORMAL);
    }

private:
    void publish_identity_tf(const rclcpp::Time & stamp) {
        geometry_msgs::msg::TransformStamped dynamic_tf;
        dynamic_tf.header.stamp = stamp;
        dynamic_tf.header.frame_id = "world_frame";
        dynamic_tf.child_frame_id = "camera_frame";
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, 0.0);
        dynamic_tf.transform.rotation.x = q.x();
        dynamic_tf.transform.rotation.y = q.y();
        dynamic_tf.transform.rotation.z = q.z();
        dynamic_tf.transform.rotation.w = q.w();
        tf_broadcaster_->sendTransform(dynamic_tf);
    }

    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
        cv_bridge::CvImagePtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
        } catch (const cv_bridge::Exception & ex) {
            RCLCPP_ERROR(this->get_logger(), "图像转换失败: %s", ex.what());
            return;
        }

        const auto stamp = rclcpp::Time(msg->header.stamp);
        publish_identity_tf(stamp);

        armor_detector::msg::ArmorTarget target = detector_->detect(cv_ptr->image, stamp);
        target.header = msg->header;
        target_pub_->publish(target);

        cv::imshow("armor_detector", cv_ptr->image);
        cv::waitKey(1);
    }

    std::string image_topic_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Publisher<armor_detector::msg::ArmorTarget>::SharedPtr target_pub_;
    std::shared_ptr<ArmorDetector> detector_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_armor_broadcaster_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DetectNode>());
    rclcpp::shutdown();
    return 0;
}
