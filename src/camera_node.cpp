#include "nyx660_ros_driver/camera_node.hpp"
#include <cv_bridge/cv_bridge.hpp>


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

    // Synchronous publishing at approximately 20 Hz
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50),
        std::bind(&CameraNode::publishFrames, this)
    );
}

void CameraNode::publishFrames() {

}