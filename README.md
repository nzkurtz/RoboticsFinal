Group 13 Robotics Final

## closest_point ROS 2 node

Reads the RPLiDAR A1M8 through the Slamtec SDK (expected at `~/ClonedRepos/rplidar_sdk`, built with `make`) and publishes the closest point once per second on `/closest_point` (`geometry_msgs/PointStamped`, in metres, frame `laser`). Points closer than 40 cm (`min_range`) are ignored.

```bash
ln -s ~/final ~/ros2_ws/src/closest_point
cd ~/ros2_ws && colcon build --packages-select closest_point
source install/setup.bash
ros2 run closest_point closest_point_node
# options: --ros-args -p serial_port:=/dev/ttyUSB0 -p baudrate:=115200 -p publish_rate:=1.0 -p frame_id:=laser -p min_range:=0.4
ros2 topic echo /closest_point
```
