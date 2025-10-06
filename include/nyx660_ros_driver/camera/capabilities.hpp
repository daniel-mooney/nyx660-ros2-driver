#ifndef CAPABILITIES_HPP
#define CAPABILITIES_HPP

namespace cv {class Mat;}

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
};

struct RgbdProvider : public RgbProvider, public DepthProvider {
    virtual ~RgbdProvider() = default;
};


#endif // CAPABILITIES_HPP