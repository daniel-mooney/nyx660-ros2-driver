#ifndef IP_CAMERA_HPP
#define IP_CAMERA_HPP

class IpCamera {
    public:
        /**
         * @brief Construct a new Ip Camera object
         * @param ip The IP address of the camera
         */
        explicit IpCamera(const char *ip);

        /**
         * @brief Connect to the IP camera
         * @return true if connection is successful, false otherwise
         */
        virtual bool connect() = 0;

        /**
         * @brief Disconnect from the IP camera
         * @return true if disconnection is successful, false otherwise
         */
        virtual bool disconnect() = 0;
};

#endif // IP_CAMERA_HPP