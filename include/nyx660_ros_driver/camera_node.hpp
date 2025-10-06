#ifndef CAMERA_NODE_HPP
#define CAMERA_NODE_HPP

#include "nyx660_ros_driver/camera/camera.hpp"

#include <memory>
#include <rclcpp/rclcpp.hpp>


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

private:
    std::unique_ptr<RgbdCamera> camera_;
};

#endif // CAMERA_NODE_HPP