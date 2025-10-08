#ifndef NYX660_DRIVER_HPP
#define NYX660_DRIVER_HPP

#include "nyx660_ros_driver/camera/camera.hpp"
#include "nyx660_ros_driver/camera/capabilities.hpp"
#include <Scepter_api.h>
#include <string>

namespace cv {class Mat;}

class Nyx660Driver : public IpCamera, public RgbdCamera {
public:
    /**
     * @brief Construct a new Nyx 660 Driver object
     * @param ip The IP address of the camera
     */
    explicit Nyx660Driver(std::string ip);

    /**
     * @brief Connect to the Nyx 660 camera
     * @return true if connection is successful, false otherwise
     */
    int Connect() override;

    /**
     * @brief Disconnect from the Nyx 660 camera
     * @return zero on success, an error code otherwise
     */
    int Disconnect() override;

    /**
     * @brief Prepare the camera to get a new frame
     */
    int GetFrameReady() override;

    std::string GetDescription() override;

    /**
     * @brief Get an RGB image from the camera
     * @note This function performs a shallow copy of the image data. Requesting
     * a new frame will make the previous rgb image data stale.
     * @param rgb The output RGB image
     * @return true if successful, false otherwise
    */
    int GetRgb(cv::Mat &rgb) override;

    /**
     * @brief Get a Depth image from the camera
     * @note This function performs a shallow copy of the image data. Requesting
     * a new frame will make the previous depth image data stale.
     * @param depth The output depth image
     * @return true if successful, false otherwise
    */
    int GetDepth(cv::Mat &depth) override;

    /**
     * @brief Get the RGB camera intrinsics
     * @param intrinsics The output camera intrinsics
     * @return zero on success, an error code otherwise
     */
    int GetRgbIntrinsics(CameraIntrinsics &intrinsics) override;

    /**
     * @brief Get the Depth camera intrinsics
     * @param intrinsics The output camera intrinsics
     * @return zero on success, an error code otherwise
     */
    int GetDepthIntrinsics(CameraIntrinsics &intrinsics) override;

    /**
     * @brief Get the RGB camera extrinsics
     * @param extrinsics The output camera extrinsics
     * @return zero on success, an error code otherwise
     */
    int GetRgbExtrinsics(CameraExtrinsics &extrinsics) override;

    /**
     * @brief Get the Depth camera extrinsics
     * @param extrinsics The output camera extrinsics
     * @return zero on success, an error code otherwise
     */
    int GetDepthExtrinsics(CameraExtrinsics &extrinsics) override;

    int GetRgbResolution(int &width, int &height) override;
    int GetDepthResolution(int &width, int &height) override;

private:
    ScDeviceHandle handle_;
    ScFrameReady last_frame_ready_;

    ScFrame rgb_frame_;
    ScFrame depth_frame_;
};

#endif // NYX660_DRIVER_HPP