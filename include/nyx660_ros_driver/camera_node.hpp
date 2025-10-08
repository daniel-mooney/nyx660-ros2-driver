#ifndef CAMERA_NODE_HPP
#define CAMERA_NODE_HPP

#include "nyx660_ros_driver/camera/camera.hpp"

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <tf2_ros/static_transform_broadcaster.h>


class CameraNode : public rclcpp::Node {
public:
    /**
     * @brief Construct a new Camera Node object
     * @param camera The camera instance to use
     * @param camera_name The name of the camera (used for topic names)
     */
    explicit CameraNode(
        std::unique_ptr<RgbdCamera> camera,
        const std::string &camera_name
    );

    ~CameraNode();

private:
    rclcpp::TimerBase::SharedPtr timer_;
    std::unique_ptr<RgbdCamera> camera_;

    cv_bridge::CvImage rgb_cvi_, depth_cvi_;
    image_transport::Publisher rgb_pub_;
    image_transport::Publisher depth_pub_;
    
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr rgb_info_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_pub_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
    sensor_msgs::msg::CameraInfo rgb_info_msg_;
    sensor_msgs::msg::CameraInfo depth_info_msg_;

    // Timer callback to publish frames
    void PublishFrames();

    // Sets up tf extrinsics
    void InitCameraExtrinsics();

    /**
     * @brief Fills out camera info messages based on camera intrinsics
     * @note Header for each message still needs to be filled out before publishing
     */
    void InitCameraInfoMessages();

    void TopicConfig();
};

#endif // CAMERA_NODE_HPP