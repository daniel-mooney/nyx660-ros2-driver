#include "nyx660_ros_driver/camera_node.hpp"
#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>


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

    // Publish extrinsics
    InitCameraExtrinsics();

    // Synchronous publishing at approximately 25 Hz
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(33),
        std::bind(&CameraNode::PublishFrames, this)
    );
}

CameraNode::~CameraNode() {
    camera_->Disconnect();
}

void CameraNode::InitCameraExtrinsics() {
    auto broadcaster = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

    CameraExtrinsics depth_extrinsics, rgb_extrinsics;
    camera_->GetDepthExtrinsics(depth_extrinsics);
    camera_->GetRgbExtrinsics(rgb_extrinsics);

    // Convert from 3x3 rotation matrix to quaternion
    tf2::Matrix3x3 R_depth(
        depth_extrinsics.R[0][0], depth_extrinsics.R[0][1], depth_extrinsics.R[0][2],
        depth_extrinsics.R[1][0], depth_extrinsics.R[1][1], depth_extrinsics.R[1][2],
        depth_extrinsics.R[2][0], depth_extrinsics.R[2][1], depth_extrinsics.R[2][2]
    );

    tf2::Quaternion q_depth;
    R_depth.getRotation(q_depth);
    q_depth.normalize();

    tf2::Matrix3x3 R_rgb(
        rgb_extrinsics.R[0][0], rgb_extrinsics.R[0][1], rgb_extrinsics.R[0][2],
        rgb_extrinsics.R[1][0], rgb_extrinsics.R[1][1], rgb_extrinsics.R[1][2],
        rgb_extrinsics.R[2][0], rgb_extrinsics.R[2][1], rgb_extrinsics.R[2][2]
    );

    tf2::Quaternion q_rgb;
    R_rgb.getRotation(q_rgb);
    q_rgb.normalize();

    // Broadcast Depth Camera TF
    geometry_msgs::msg::TransformStamped depth_tf_msg;
    depth_tf_msg.header.stamp = this->get_clock()->now();
    depth_tf_msg.header.frame_id = "base_link";
    depth_tf_msg.child_frame_id = "depth_camera_link";

    depth_tf_msg.transform.translation.x = depth_extrinsics.t[0];
    depth_tf_msg.transform.translation.y = depth_extrinsics.t[1];
    depth_tf_msg.transform.translation.z = depth_extrinsics.t[2];

    depth_tf_msg.transform.rotation.x = q_depth.x();
    depth_tf_msg.transform.rotation.y = q_depth.y();
    depth_tf_msg.transform.rotation.z = q_depth.z();
    depth_tf_msg.transform.rotation.w = q_depth.w();

    broadcaster->sendTransform(depth_tf_msg);

    // Broadcast RGB Camera TF
    geometry_msgs::msg::TransformStamped rgb_tf_msg;
    rgb_tf_msg.header.stamp = this->get_clock()->now();
    rgb_tf_msg.header.frame_id = "base_link";
    rgb_tf_msg.child_frame_id = "rgb_camera_link";

    rgb_tf_msg.transform.translation.x = rgb_extrinsics.t[0];
    rgb_tf_msg.transform.translation.y = rgb_extrinsics.t[1];
    rgb_tf_msg.transform.translation.z = rgb_extrinsics.t[2];

    rgb_tf_msg.transform.rotation.x = q_rgb.x();
    rgb_tf_msg.transform.rotation.y = q_rgb.y();
    rgb_tf_msg.transform.rotation.z = q_rgb.z();
    rgb_tf_msg.transform.rotation.w = q_rgb.w();

    broadcaster->sendTransform(rgb_tf_msg);

    RCLCPP_INFO(this->get_logger(), "Published camera extrinsics via TF");
}

void CameraNode::PublishFrames() {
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