#include "nyx660_ros_driver/camera_node.hpp"
#include "nyx660_ros_driver/nyx660_driver.hpp"

#include <rclcpp/rclcpp.hpp>
#include <memory>


int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);

    auto camera = std::make_unique<Nyx660Driver>("192.168.1.100");
    auto camera_node = std::make_shared<CameraNode>(std::move(camera), "nyx660");

    rclcpp::spin(camera_node);
    rclcpp::shutdown();

    return EXIT_SUCCESS;
}