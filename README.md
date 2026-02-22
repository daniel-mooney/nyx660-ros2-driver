# NYX660 ROS2 Driver

This repository provides a refactored implementation of the [original NYX660 ROS2 driver](https://github.com/ScepterSW/ScepterSDK/tree/master/3rd-PartyPlugin/ROS2/src/ScepterROS). The updated driver achieves a higher effective publish rate (approximately 25 Hz compared to 15 Hz in the original implementation) and uses `image_transport` rather than raw image publishers for improved flexibility and efficiency.

Detailed hardware documentation for the NYX660 time-of-flight camera is available on the [official product page](https://industry.goermicro.com/product/nyx-series). Software integration details are provided via the [Scepter SDK repository](https://github.com/ScepterSW/ScepterSDK).

## Dependencies

Download and install the Scepter SDK by following the instructions in the SDK repository linked above.

After cloning this repository into a ROS2 colcon workspace, install ROS2 dependencies with:

```bash
sudo apt update
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

## Build

Build the package using:

```bash
colcon build --packages-select nyx660_ros_driver --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

## Performance Profiling

If the observed frame rate is lower than expected, profile the running node using:

```bash
sudo perf record -F 99 -g -p $(pgrep nyx660_driver) -- sleep 10
sudo perf report
```
