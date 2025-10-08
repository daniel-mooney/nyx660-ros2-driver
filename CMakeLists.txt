cmake_minimum_required(VERSION 3.8)
project(nyx660_ros_driver)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()


# Add ScepterSDK to the build process
set(ScepterSDK_DIR "$ENV{HOME}/ScepterSDK")
set(OS_arch AArch64)    # ARM Linux

find_library(
  SCEPTER_API_LIB
  NAMES Scepter_api
  PATHS ${ScepterSDK_DIR}/BaseSDK/${OS_arch}/Lib
  REQUIRED
)

include_directories(
  include
  ${ScepterSDK_DIR}/BaseSDK/${OS_arch}/Include
)


# Put everything together...create the executable node
add_executable(
  nyx660_driver
  src/main.cpp
  src/camera_node.cpp
  src/nyx660_driver.cpp
)

ament_target_dependencies(nyx660_driver rclcpp sensor_msgs image_transport tf2_ros tf2 cv_bridge OpenCV Eigen3)
target_link_libraries(nyx660_driver ${SCEPTER_API_LIB})

install(TARGETS
  nyx660_driver
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
