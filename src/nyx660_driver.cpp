#include "nyx660_ros_driver/nyx660_driver.hpp"
#include <Scepter_api.h>
#include <opencv2/opencv.hpp>


Nyx660Driver::Nyx660Driver(std::string ip) : IpCamera(ip), handle_(0) {

}

int Nyx660Driver::Connect() {
    ScStatus status = scInitialize();       // initialise API

    if (status != ScStatus::SC_OK) {
        return status;
    }
}

void Nyx660Driver::Disconnect() {
    // Implement disconnection logic if needed
}

int Nyx660Driver::GetFrameReady(){
    last_frame_ready_ = {0};    // reset frame ready object
    ScStatus status = scGetFrameReady(handle_, 50, &last_frame_ready_);

    return status;
}

int Nyx660Driver::GetRgb(cv::Mat &rgb) {
    return true;
}

int Nyx660Driver::GetDepth(cv::Mat &depth) {
    return true;
}