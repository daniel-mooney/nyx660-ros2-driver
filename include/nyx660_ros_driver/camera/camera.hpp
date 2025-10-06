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
    virtual bool connect() = 0;
    virtual void disconnect() = 0;
};

/**
 * @brief A camera that provides both RGB and Depth images
 */
class RgbdCamera : public Camera, public RgbdProvider {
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
    explicit IpCamera(const char *ip) : ip_(ip) {};
    virtual ~IpCamera() = default;

protected:
    std::string ip_;
};

#endif // IP_CAMERA_HPP