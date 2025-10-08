#include "nyx660_ros_driver/nyx660_driver.hpp"
#include <Scepter_api.h>
#include <opencv2/opencv.hpp>


Nyx660Driver::Nyx660Driver(std::string ip)
    : IpCamera(ip)
    , handle_(0)
    , last_frame_ready_({0})
    , rgb_frame_({0}) 
    , depth_frame_({0})
{}

int Nyx660Driver::Connect() {
    // initialise API
    ScStatus status = scInitialize();
    if (status != ScStatus::SC_OK) return status;
    

    // status = scOpenDeviceByIP(ip_.c_str(), &handle_);
    // if (status != ScStatus::SC_OK) return status;
    uint32_t device_count = 0;
    status = scGetDeviceCount(&device_count, 3000);
    if (status != ScStatus::SC_OK) return status;

    ScDeviceInfo *device_info_list = new ScDeviceInfo[device_count];
    status = scGetDeviceInfoList(device_count, device_info_list);
    if (status != ScStatus::SC_OK) {
        delete[] device_info_list;
        return status;
    }

    ScDeviceInfo *device_info = &device_info_list[0];
    status = scOpenDeviceBySN(device_info->serialNumber, &handle_);
    delete[] device_info_list;
    if (status != ScStatus::SC_OK) return status;

    status = scSetFrameRate(handle_, 30);
    if (status != ScStatus::SC_OK) return status;

    // // Don't default to JPEG stream, use uncompressed
    // status = scSetColorPixelFormat(handle_, SC_PIXEL_FORMAT_BGR_888);
    // if (status != ScStatus::SC_OK) return status;

    status = scStartStream(handle_);
    if (status != ScStatus::SC_OK) return status;

    // // Enable frame transformations
    // status = scSetTransformColorImgToDepthSensorEnabled(handle_, true);
    // if (status != ScStatus::SC_OK) return status;

    // status = scSetTransformDepthImgToColorSensorEnabled(handle_, true);

    return status;
}

int Nyx660Driver::Disconnect() {
    ScStatus status = scStopStream(handle_);
    if (status != ScStatus::SC_OK) return status;

    status = scCloseDevice(&handle_);
    if (status != ScStatus::SC_OK) return status;

    status = scShutdown();

    return status;
}

int Nyx660Driver::GetFrameReady(){
    uint16_t wait_time = 33; // ms
    last_frame_ready_ = {0};    // reset frame ready object
    ScStatus status = scGetFrameReady(
        handle_,
        wait_time,
        &last_frame_ready_
    );

    return status;
}

std::string Nyx660Driver::GetDescription() {
    int32_t frame_rate = 0;
    ScWorkMode mode;

    ScStatus status = scGetFrameRate(handle_, &frame_rate);
    status = scGetWorkMode(handle_, &mode);

    std::ostringstream description;
    description 
        << "Frame Rate: " << frame_rate << " FPS"
        << ", Work Mode: " << static_cast<int>(mode);
    return description.str();
}

int Nyx660Driver::GetRgb(cv::Mat &rgb) {
    if (last_frame_ready_.color != 1) {
        return ScStatus::SC_NO_PROPERTY_VALUE_GET;
    }

    ScStatus status = scGetFrame(handle_, SC_COLOR_FRAME, &rgb_frame_);
    if (status != ScStatus::SC_OK) return status;

    // Shallow copy to cv::Mat
    rgb = cv::Mat(
        rgb_frame_.height,
        rgb_frame_.width,
        CV_8UC3,
        rgb_frame_.pFrameData
    );

    return status;
}

int Nyx660Driver::GetDepth(cv::Mat &depth) {
    if (last_frame_ready_.depth != 1) {
        return ScStatus::SC_NO_PROPERTY_VALUE_GET;
    }

    ScStatus status = scGetFrame(handle_, SC_DEPTH_FRAME, &depth_frame_);
    if (status != ScStatus::SC_OK) return status;

    // Shallow copy to cv::Mat
    depth = cv::Mat(
        depth_frame_.height,
        depth_frame_.width,
        CV_16UC1,
        depth_frame_.pFrameData
    );

    return status;
}

int Nyx660Driver::GetRgbIntrinsics(CameraIntrinsics &intrinsics) {
    ScSensorIntrinsicParameters sc_intrinsics;

    ScStatus status = scGetSensorIntrinsicParameters(handle_, SC_COLOR_SENSOR, &sc_intrinsics);
    if (status != ScStatus::SC_OK) return status;

    intrinsics.fx = sc_intrinsics.fx;
    intrinsics.fy = sc_intrinsics.fy;
    intrinsics.cx = sc_intrinsics.cx;
    intrinsics.cy = sc_intrinsics.cy;
    intrinsics.k1 = sc_intrinsics.k1;
    intrinsics.k2 = sc_intrinsics.k2;
    intrinsics.k3 = sc_intrinsics.k3;
    intrinsics.k4 = sc_intrinsics.k4;
    intrinsics.k5 = sc_intrinsics.k5;
    intrinsics.k6 = sc_intrinsics.k6;
    intrinsics.p1 = sc_intrinsics.p1;
    intrinsics.p2 = sc_intrinsics.p2;

    return status;
}

int Nyx660Driver::GetDepthIntrinsics(CameraIntrinsics &intrinsics) {
    ScSensorIntrinsicParameters sc_intrinsics;

    ScStatus status = scGetSensorIntrinsicParameters(handle_, SC_TOF_SENSOR, &sc_intrinsics);
    if (status != ScStatus::SC_OK) return status;

    intrinsics.fx = sc_intrinsics.fx;
    intrinsics.fy = sc_intrinsics.fy;
    intrinsics.cx = sc_intrinsics.cx;
    intrinsics.cy = sc_intrinsics.cy;
    intrinsics.k1 = sc_intrinsics.k1;
    intrinsics.k2 = sc_intrinsics.k2;
    intrinsics.k3 = sc_intrinsics.k3;
    intrinsics.k4 = sc_intrinsics.k4;
    intrinsics.k5 = sc_intrinsics.k5;
    intrinsics.k6 = sc_intrinsics.k6;
    intrinsics.p1 = sc_intrinsics.p1;
    intrinsics.p2 = sc_intrinsics.p2;

    return status;
}

int Nyx660Driver::GetRgbExtrinsics(CameraExtrinsics &extrinsics) {
    // Camera frame is defined as the color camera frame
    double identity_rotation[3][3] = {
        {1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0},
        {0.0, 0.0, 1.0}
    };
    std::memcpy(extrinsics.R, identity_rotation, sizeof(identity_rotation));

    double zero_translation[3] = {0.0, 0.0, 0.0};
    std::memcpy(extrinsics.t, zero_translation, sizeof(zero_translation));

    return EXIT_SUCCESS;
}

int Nyx660Driver::GetDepthExtrinsics(CameraExtrinsics &extrinsics) {
    ScSensorExtrinsicParameters sc_extrinsics;

    ScStatus status = scGetSensorExtrinsicParameters(handle_, &sc_extrinsics);
    if (status != ScStatus::SC_OK) return status;

    std::memcpy(extrinsics.R, sc_extrinsics.rotation, sizeof(sc_extrinsics.rotation));
    std::memcpy(extrinsics.t, sc_extrinsics.translation, sizeof(sc_extrinsics.translation));

    return status;
}

int Nyx660Driver::GetRgbResolution(int &width, int &height) {
    ScStatus status = scGetColorResolution(handle_, &width, &height);
    if (status != ScStatus::SC_OK) return status;

    return status;
}

int Nyx660Driver::GetDepthResolution(int &width, int &height) {
    // Not implemented in Scepter API
    return -1;
}