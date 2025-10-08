#include "nyx660_ros_driver/camera_node.hpp"
#include <cv_bridge/cv_bridge.hpp>
// #include <tf2_ros


CameraNode::CameraNode(
    std::unique_ptr<RgbdCamera> camera,
    const std::string &camera_name
) : rclcpp::Node("camera_node"), camera_(std::move(camera)) {

    auto qos = rclcpp::SensorDataQoS().get_rmw_qos_profile();

    rgb_pub_ = image_transport::create_publisher(
        this,
        camera_name + "/rgb/image_raw",
        qos
    );

    depth_pub_ = image_transport::create_publisher(
        this,
        camera_name + "/depth/image_raw",
        qos
    );

    int status = camera_->Connect();
    if (status != 0) {
        RCLCPP_ERROR(this->get_logger(), "Failed to connect to camera: %d", status);
        throw std::runtime_error("Failed to connect to camera");
    }

    RCLCPP_INFO(this->get_logger(), "Connected to camera");
    RCLCPP_INFO(this->get_logger(), "%s", camera_->GetDescription().c_str());

    // Synchronous publishing at approximately 25 Hz
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(33),
        std::bind(&CameraNode::publishFrames, this)
    );
}

CameraNode::~CameraNode() {
    camera_->Disconnect();
}

void CameraNode::publishFrames() {
    cv::Mat rgb, depth;

    // Convert to ROS messages and publish
    camera_->GetFrameReady();

    std_msgs::msg::Header header;
    header.stamp = this->now();
    header.frame_id = "camera_link";

    if (!camera_->GetRgb(rgb)) {
        auto rgb_msg = cv_bridge::CvImage(
            header,
            "bgr8",
            rgb
        ).toImageMsg();
        rgb_pub_.publish(rgb_msg);
    }

    if (!camera_->GetDepth(depth)) {
        auto depth_msg = cv_bridge::CvImage(
            header,
            "16UC1",
            depth
        ).toImageMsg();
        depth_pub_.publish(depth_msg);
    }
}