#ifndef IP_CAMERA_HPP
#define IP_CAMERA_HPP

#include "nyx660_ros_driver/camera/capabilities.hpp"
#include <string>



/**
 * @brief Abstract base class for a camera
 */
class Camera {
public:
    virtual ~Camera() = default;

    /**
     * @brief Connect to the camera
     * @return zero on success, an error code otherwise
     */
    virtual int Connect() = 0;

    /**
     * @brief Disconnect from the camera
     * @return zero on success, an error code otherwise
     */
    virtual int Disconnect() = 0;

    /**
     * @brief Prepare the camera to get a new frame
     * @return zero on success, an error code otherwise
     */
    virtual int GetFrameReady() = 0;

    virtual std::string GetDescription() = 0;
};

/**
 * @brief A camera that provides both RGB and Depth images
 */
class RgbdCamera : public Camera, public RgbProvider, public DepthProvider {
public:
    virtual ~RgbdCamera() = default;
};

/**
 * @brief A camera that connects via IP through a network
 */
class IpCamera : public Camera {
public:
    /**
    * @brief Construct a new Ip Camera object  
    * @param ip The IP address of the camera
    */
    explicit IpCamera(std::string ip) : ip_(ip) {};
    virtual ~IpCamera() = default;

    std::string getIp() const { return ip_; }

protected:
    std::string ip_;
};

#endif // IP_CAMERA_HPP