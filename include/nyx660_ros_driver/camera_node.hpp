#ifndef CAMERA_NODE_HPP
#define CAMERA_NODE_HPP

#include "nyx660_ros_driver/camera/camera.hpp"

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>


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

    // Timer callback to publish frames
    void publishFrames();
};

#endif // CAMERA_NODE_HPP