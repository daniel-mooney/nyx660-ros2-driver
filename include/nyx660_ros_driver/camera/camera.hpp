#ifndef IP_CAMERA_HPP
#define IP_CAMERA_HPP

#include "nyx660_ros_driver/camera/capabilities.hpp"
#include <string>

struct CameraIntrinsics {
    double fx, fy;                      // Focal lengths (pixels)
    double cx, cy;                      // Principal point (pixels)
    double k1, k2, k3, k4, k5, k6;      // Radial distortion coefficients
    double p1, p2;                      // Tangential distortion coefficients
};

struct CameraExtrinsics {
    double rotation[3][3];   // 3x3 rotation matrix
    double translation[3];   // Translation vector
};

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

class RgbCamera : public Camera, public RgbProvider {
public:
    virtual ~RgbCamera() = default;
    virtual int GetRgbIntrinsics(CameraIntrinsics &intrinsics) = 0;
    virtual int GetRgbExtrinsics(CameraExtrinsics &extrinsics) = 0;
};

class DepthCamera : public Camera, public DepthProvider {
public:
    virtual ~DepthCamera() = default;
    virtual int GetDepthIntrinsics(CameraIntrinsics &intrinsics) = 0;
    virtual int GetDepthExtrinsics(CameraExtrinsics &extrinsics) = 0;
};

class IrCamera : public Camera, public IrProvider {
public:
    virtual ~IrCamera() = default;
    virtual int GetIrIntrinsics(CameraIntrinsics &intrinsics) = 0;
    virtual int GetIrExtrinsics(CameraExtrinsics &extrinsics) = 0;
};

/**
 * @brief A camera that provides both RGB and Depth images
 */
class RgbdCamera : public RgbCamera, public DepthCamera {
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