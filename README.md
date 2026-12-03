# Proximity scanner

A ROS 2 Humble node that turns a lidar point cloud into the clearance between
the robot's footprint and the nearest obstacle in each of 24 sectors around
its perimeter. Work in progress: the cloud is not yet transformed, so the
clearances are only meaningful for a cloud already expressed in `base_link`.

## Packages

- `proximity_scanner`: the scanner, built as an `rclcpp` component. It
  subscribes to `points` (`sensor_msgs/PointCloud2`), to be remapped to the
  lidar's topic, and publishes `proximity` (`DirectionalClearance`). Load it
  into the same component container as the Velodyne nodes, with intra-process
  communication enabled, so it receives each cloud without serialisation. It is
  also built as the standalone executable `proximity_scanner_node`.
- `proximity_scanner_interfaces`: the `DirectionalClearance` message and its
  `ClearanceSector`s. Sector 0 is at the middle of the front, and the index
  increases counter-clockwise when viewed from above; the message definition
  shows the layout. A sector without a measurement reports `STATUS_UNKNOWN`,
  which does not mean free space.
- `proximity_scanner_rviz`: an RViz display for `DirectionalClearance`, styled
  like a car's parking sensor display. On the ground (z = 0 in the message
  frame) it fills each sector from the footprint up to its nearest obstacle,
  which is marked with a dot. The fill changes colour in steps at the alarm
  distances set in the display's properties: deep orange for a continuous
  alarm, lighter orange for high- and low-frequency alarms, and pale blue
  without an alarm. Unknown sectors are grey over the whole range. The full
  shape of all sectors is always drawn underneath in faint grey. Add it in
  RViz with *Add → By topic → /proximity*, or *By display
  type → proximity_scanner_rviz → DirectionalClearance*. Its footprint
  properties must match the scanner's footprint. Until the scanner transforms
  the cloud into `base_link`, the message frame is the lidar's, so the
  footprint is drawn around the lidar.

## Development container

Open the repository in a devcontainer-aware IDE (CLion, VS Code) or with the
devcontainer CLI. The image is based on `ros:humble-ros-base` and installs:

- every dependency declared in the packages' `package.xml` files, through
  rosdep;
- the Velodyne driver (`ros-humble-velodyne`) and the MCAP rosbag2 storage
  plugin, to run the scanner against a live lidar or a recorded bag;
- clang, clangd, ccache, Ninja, gdb and the colcon tools.

The repository is mounted at `/workspaces/ros_ws/src`. The build, install, log
and home directories live in named volumes, so they survive container
rebuilds. Build and run inside the container:

```bash
colcon build
source install/setup.bash
ros2 run proximity_scanner proximity_scanner_node --ros-args -r points:=/velodyne_points
```

Colcon defaults (Ninja, clang, ccache, symlink install, a compilation database)
are in `.devcontainer/colcon/defaults.yaml`. A dependency added to a
`package.xml` is installed on the next container start; rebuild the container
to bake it into the image.
