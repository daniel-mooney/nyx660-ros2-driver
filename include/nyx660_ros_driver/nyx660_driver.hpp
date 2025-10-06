#ifndef NYX660_DRIVER_HPP
#define NYX660_DRIVER_HPP

#include "nyx660_ros_driver/camera/camera.hpp"
#include "nyx660_ros_driver/camera/capabilities.hpp"
#include <Scepter_api.h>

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
     * @return true if disconnection is successful, false otherwise
     */
    void Disconnect() override;

    /**
     * @brief Prepare the camera to get a new frame
     */
    int GetFrameReady() override;

    /**
     * @brief Get an RGB image from the camera
     * @param rgb The output RGB image
     * @return true if successful, false otherwise
    */
    int GetRgb(cv::Mat &rgb) override;

    /**
     * @brief Get a Depth image from the camera
     * @param depth The output depth image
     * @return true if successful, false otherwise
    */
    int GetDepth(cv::Mat &depth) override;
    
private:
    ScDeviceHandle handle_;
    ScFrameReady last_frame_ready_;
};

#endif // NYX660_DRIVER_HPP