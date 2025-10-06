#ifndef CAMERA_NODE_HPP
#define CAMERA_NODE_HPP

#include <rclcpp/rclcpp.hpp>


class CameraNode : public rclcpp::Node {
    public:
        /**
         * @brief Construct a new Camera Node object
         * @param ip The IP address of the camera
         * @param camera_name The name of the camera, used for ROS topics
         */
        explicit CameraNode(const char *ip, const char *camera_name);
};

#endif // CAMERA_NODE_HPP