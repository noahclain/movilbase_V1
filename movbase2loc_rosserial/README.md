# Testing the port using socat
socat -d -d PTY,raw,echo=0 PTY,raw,echo=0

# launch ROS2 rosserial
ros2 run movbase2loc_rosserial serial_node --ros-args -p port:=/dev/pts/4

# Send reference inside ROS2 
ros2 topic pub /references/torques movbase2loc_msgs/msg/Wheels "{right: 1.0, left: 2.0, front: 3.0}" --once
