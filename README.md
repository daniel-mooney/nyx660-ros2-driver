# bovision_nyx660

```bash
colcon build --packages-select nyx660_ros_driver --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

```bash
sudo perf record -F 99 -g -p $(pgrep nyx660_driver) -- sleep 10
sudo perf report
```

```bash
htop
```

```bash
ros2 param set /your_node compressed_image_transport.jpeg_quality 70
```

## Notes
Camera extrinsics define the transformation from depth frame to color frame i.e. color frame is the camera frame.

- Extrinics of color frame may be a bug...


## TODO
- Use params to set things like FPS, resolution, etc.