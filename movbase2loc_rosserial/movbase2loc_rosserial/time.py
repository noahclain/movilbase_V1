import struct

def time_serialize_ros1(rcl_time) -> bytes:
    # Extract seconds and nanoseconds from the rclpy Time object
    secs, nsecs = rcl_time.seconds_nanoseconds()

    # ROS 1 'time' field is serialized as two unsigned 32-bit integers (LE):
    # secs (uint32) followed by nsecs (uint32)
    return struct.pack('<II', secs, nsecs)
