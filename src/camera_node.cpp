#include "nyx660_ros_driver/camera_node.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>


CameraNode::CameraNode(
    std::unique_ptr<RgbdCamera> camera,
    const std::string &camera_name
) : rclcpp::Node("nyx660"), camera_(std::move(camera)) {
    RCLCPP_INFO(this->get_logger(), "Starting Nyx660 Camera Node");
    TopicConfig();      // must get called before publishers
	
    // Setup publishers
    auto qos = rclcpp::SensorDataQoS();

    rgb_pub_ = image_transport::create_publisher(
        this,
        camera_name + "/rgb/image_raw",
        qos.get_rmw_qos_profile()
    );

    depth_pub_ = image_transport::create_publisher(
        this,
        camera_name + "/depth/image_raw",
        qos.get_rmw_qos_profile()
    );

    rgb_info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>(
        camera_name + "/rgb/camera_info",
        qos
    );

    depth_info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>(
        camera_name + "/depth/camera_info",
        qos
    );

    // Setup camera
    int status = camera_->Connect();
    if (status != 0) {
        RCLCPP_ERROR(this->get_logger(), "Failed to connect to camera: %d", status);
        throw std::runtime_error("Failed to connect to camera");
    }

    RCLCPP_INFO(this->get_logger(), "Connected to camera");
    RCLCPP_INFO(this->get_logger(), "%s", camera_->GetDescription().c_str());

    InitCameraExtrinsics();
    InitCameraInfoMessages();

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
    broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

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

    broadcaster_->sendTransform(depth_tf_msg);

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

    broadcaster_->sendTransform(rgb_tf_msg);

    RCLCPP_INFO(this->get_logger(), "Published camera extrinsics via TF");
}


void CameraNode::InitCameraInfoMessages() {
    CameraIntrinsics rgb_intrinsics;
    CameraIntrinsics depth_intrinsics;

    camera_->GetRgbIntrinsics(rgb_intrinsics);
    camera_->GetDepthIntrinsics(depth_intrinsics);

    // Note: no resolution for depth image, only rgb
    int rgb_width, rgb_height;
    camera_->GetRgbResolution(rgb_width, rgb_height);

    // Fill out RGB camera info message
    rgb_info_msg_.height = rgb_height;
    rgb_info_msg_.width = rgb_width;

    // Distortion model and coefficients
    rgb_info_msg_.distortion_model = "plumb_bob";
    rgb_info_msg_.d = {
        rgb_intrinsics.k1,
        rgb_intrinsics.k2,
        rgb_intrinsics.p1,
        rgb_intrinsics.p2,
        rgb_intrinsics.k3
    };

    // Intrinsic camera matrix
    rgb_info_msg_.k = {
        rgb_intrinsics.fx, 0.0, rgb_intrinsics.cx,
        0.0, rgb_intrinsics.fy, rgb_intrinsics.cy,
        0.0, 0.0, 1.0
    };

    // Rectification matrix (identity for monocular camera)
    rgb_info_msg_.r = {
        1.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0.0, 0.0, 1.0
    };

    // Projection matrix
    rgb_info_msg_.p = {
        rgb_intrinsics.fx, 0.0, rgb_intrinsics.cx, 0.0,
        0.0, rgb_intrinsics.fy, rgb_intrinsics.cy, 0.0,
        0.0, 0.0, 1.0, 0.0
    };

    // Fill out Depth camera info message
    depth_info_msg_ = rgb_info_msg_;

    // 480p depth image
    depth_info_msg_.height = 480;
    depth_info_msg_.width = 640;

    // Distortion model and coefficients
    depth_info_msg_.distortion_model = "plumb_bob";
    depth_info_msg_.d = {
        depth_intrinsics.k1,
        depth_intrinsics.k2,
        depth_intrinsics.p1,
        depth_intrinsics.p2,
        depth_intrinsics.k3
    };

    // Intrinsic camera matrix
    depth_info_msg_.k = {
        depth_intrinsics.fx, 0.0, depth_intrinsics.cx,
        0.0, depth_intrinsics.fy, depth_intrinsics.cy,
        0.0, 0.0, 1.0
    };

    // Projection matrix
    depth_info_msg_.p = {
        depth_intrinsics.fx, 0.0, depth_intrinsics.cx, 0.0,
        0.0, depth_intrinsics.fy, depth_intrinsics.cy, 0.0,
        0.0, 0.0, 1.0, 0.0
    };

    RCLCPP_INFO(this->get_logger(), "Initialized camera info messages");
}

void CameraNode::PublishFrames() {
    cv::Mat rgb, depth;

    // Convert to ROS messages and publish
    camera_->GetFrameReady();

    std_msgs::msg::Header header;
    header.stamp = this->now();
    header.frame_id = "base_link";

    // Only publish images if we successfully retrieved them
    if (!camera_->GetRgb(rgb)) {
        auto rgb_msg = cv_bridge::CvImage(
            header,
            "bgr8",
            rgb
        ).toImageMsg();
        rgb_pub_.publish(rgb_msg);

        // Update and publish RGB camera info
        rgb_info_msg_.header = header;
        rgb_info_pub_->publish(rgb_info_msg_);
    }

    if (!camera_->GetDepth(depth)) {
        auto depth_msg = cv_bridge::CvImage(
            header,
            "16UC1",
            depth
        ).toImageMsg();
        depth_pub_.publish(depth_msg);

        // Update and publish Depth camera info
        depth_info_msg_.header = header;
        depth_info_pub_->publish(depth_info_msg_);
    }
}

// TODO: kind of jank hardcoded function.
void CameraNode::TopicConfig() {
    const char *kDepthKey = "nyx660.depth.image_raw.enable_pub_plugins";
    const char *kRgbKey = "nyx660.rgb.image_raw.enable_pub_plugins";

    std::vector<std::string> depth_topics = {
        "image_transport/compressedDepth",
    };

    std::vector<std::string> rgb_topics = {
        "image_transport/compressed"
    };

    this->declare_parameter<std::vector<std::string>>(kDepthKey, depth_topics);
    this->declare_parameter<std::vector<std::string>>(kRgbKey,   rgb_topics);
}
