#ifndef CAPABILITIES_HPP
#define CAPABILITIES_HPP

namespace cv {class Mat;}

struct CameraIntrinsics {
    double fx, fy;                      // Focal lengths (pixels)
    double cx, cy;                      // Principal point (pixels)
    double k1, k2, k3, k4, k5, k6;      // Radial distortion coefficients
    double p1, p2;                      // Tangential distortion coefficients
};

struct CameraExtrinsics {
    double R[3][3];     // 3x3 rotation matrix
    double t[3];        // Translation vector
};

/**
 * @brief Provides RGB image data
 */
struct RgbProvider {
    virtual ~RgbProvider() = default;

    /**
     * @brief Get an RGB image from the camera
     * @param rgb The output RGB image
     * @return zero on success, an error code otherwise
     */
    virtual int GetRgb(cv::Mat &rgb) = 0;

    virtual int GetRgbIntrinsics(CameraIntrinsics &intrinsics) = 0;
    virtual int GetRgbExtrinsics(CameraExtrinsics &extrinsics) = 0;
    virtual int GetRgbResolution(int &width, int &height) = 0;
};

/**
 * @brief Provides Depth image data
 */
struct DepthProvider {
    virtual ~DepthProvider() = default;

    /**
     * @brief Get a Depth image from the camera
     * @param depth The output depth image
     * @return zero on success, an error code otherwise
     */
    virtual int GetDepth(cv::Mat &depth) = 0;

    virtual int GetDepthIntrinsics(CameraIntrinsics &intrinsics) = 0;
    virtual int GetDepthExtrinsics(CameraExtrinsics &extrinsics) = 0;
    virtual int GetDepthResolution(int &width, int &height) = 0;
};

/**
 * @brief Provides Infrared image data
 */
struct IrProvider {
    virtual ~IrProvider() = default;

    /**
     * @brief Get an Infrared image from the camera
     * @param ir The output infrared image
     * @return zero on success, an error code otherwise
     */
    virtual int GetIr(cv::Mat &ir) = 0;

    virtual int GetIrIntrinsics(CameraIntrinsics &intrinsics) = 0;
    virtual int GetIrExtrinsics(CameraExtrinsics &extrinsics) = 0;
    virtual int GetIrResolution(int &width, int &height) = 0;
};

#endif // CAPABILITIES_HPP