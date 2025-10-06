#ifndef NYX660_DRIVER_HPP
#define NYX660_DRIVER_HPP

#include "ip_camera.hpp"

#include <rclcpp/rclcpp.hpp>


class Nyx660Driver : public IpCamera {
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
        bool disconnect() override;
};

#endif // NYX660_DRIVER_HPP