#ifndef NYX660_DRIVER_HPP
#define NYX660_DRIVER_HPP

#include "nyx660_ros_driver/camera/camera.hpp"
#include "nyx660_ros_driver/camera/capabilities.hpp"
#include <opencv2/opencv.hpp>
    

class Nyx660Driver : public IpCamera, public RgbdCamera {
    public:
        /**
         * @brief Construct a new Nyx 660 Driver object
         * @param ip The IP address of the camera
         */
        explicit Nyx660Driver(const char *ip);

        /**
         * @brief Connect to the Nyx 660 camera
         * @return true if connection is successful, false otherwise
         */
        bool connect() override;

        /**
         * @brief Disconnect from the Nyx 660 camera
         * @return true if disconnection is successful, false otherwise
         */
        void disconnect() override;

        /**
         * @brief Get an RGB image from the camera
         * @param rgb The output RGB image
         * @return true if successful, false otherwise
         */
        bool GetRgb(cv::Mat &rgb) override;

        /**
         * @brief Get a Depth image from the camera
         * @param depth The output depth image
         * @return true if successful, false otherwise
         */
        bool GetDepth(cv::Mat &depth) override;
};

#endif // NYX660_DRIVER_HPP