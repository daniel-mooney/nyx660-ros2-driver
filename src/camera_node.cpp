#include "nyx660_ros_driver/camera_node.hpp"
#include <cv_bridge/cv_bridge.hpp>


CameraNode::CameraNode(
    std::unique_ptr<RgbdCamera> camera,
    const std::string &camera_name
) : rclcpp::Node("camera_node"), camera_(std::move(camera)) {

    auto qos = rclcpp::SensorDataQoS(rclcpp::KeepLast(1))
        .best_effort()
        .durability_best_available()
        .get_rmw_qos_profile();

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
    } else {
        RCLCPP_INFO(this->get_logger(), "Connected to camera");
    }

    // Synchronous publishing at approximately 20 Hz
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(10),
        std::bind(&CameraNode::publishFrames, this)
    );
}

CameraNode::~CameraNode() {
    camera_->Disconnect();
}

void CameraNode::publishFrames() {
    cv::Mat rgb, depth;

    camera_->GetFrameReady();
    camera_->GetRgb(rgb);
    camera_->GetDepth(depth);

    // Convert to ROS messages and publish
    std_msgs::msg::Header header;
    header.stamp = this->now();
    header.frame_id = "camera_link";

    auto rgb_msg = cv_bridge::CvImage(
        header,
        "bgr8",
        rgb
    ).toImageMsg();

    auto depth_msg = cv_bridge::CvImage(
        header,
        "16UC1",
        depth
    ).toImageMsg();

    rgb_pub_.publish(rgb_msg);
    depth_pub_.publish(depth_msg);
}