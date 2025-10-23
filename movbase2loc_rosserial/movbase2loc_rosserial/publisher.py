import struct
from movbase2loc_msgs.msg import Wheels
from std_msgs.msg import UInt16


class WheelsPublisher:
    def __init__(self, topic_name: str, node):
        self._pub = node.create_publisher(
            msg_type=Wheels,
            topic=topic_name,
            qos_profile=10
        )

    def publish(self, raw_data: bytes):
        # Unpack three floats from the incoming byte payload
        right, left, front = struct.unpack('<fff', raw_data)
        # Create and populate the Wheels message
        msg = Wheels()
        msg.right = right
        msg.left = left
        msg.front = front
        # Publish the message
        self._pub.publish(msg)

class UInt16Publisher:
    def __init__(self, topic_name: str, node):
        self._pub = node.create_publisher(
            msg_type=UInt16,
            topic=topic_name,
            qos_profile=10
        )

    def publish(self, raw_data: bytes):
        (value,) = struct.unpack('<H', raw_data)
        msg = UInt16()
        msg.data = value
        self._pub.publish(msg)

class PublisherFactory:
    """
    Factory to create appropriate ROS2 publishers based on topic info.
    """

    _publishers = {
        '/sensors/encoders': WheelsPublisher,
        '/sensors/currents': WheelsPublisher,
        '/Launchpad/response': UInt16Publisher,
    }

    @classmethod
    def create(cls, topic_info, node):
        topic = topic_info.topic_name
        publisher_cls = cls._publishers.get(topic)
        if publisher_cls is None:
            raise KeyError(f"No publisher registered for topic '{topic}'")
        publisher = publisher_cls(topic, node)
        return publisher.publish
