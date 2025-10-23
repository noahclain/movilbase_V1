import importlib
import struct
from typing import Any, Callable, Dict

import rclpy
from rclpy.qos import QoSProfile, QoSReliabilityPolicy


class Subscriber:
    """
    Forwards messages from ROS 2 to the serial device using a provided encoder.
    """
    def __init__(
        self,
        parent,
        topic_info: Any,
        msg_cls: Any,
        encoder: Callable[[Any], bytes],
    ):
        self.parent = parent
        self.topic = topic_info.topic_name
        self.topic_id = topic_info.topic_id
        self.message_type = topic_info.message_type
        self.encoder = encoder

        qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE)
        self.sub = parent.node.create_subscription(msg_cls, self.topic, self.callback, qos)
        parent.node.get_logger().info(f"Subscribed to {self.topic}")

    def callback(self, msg: Any):
        payload = self.encoder(msg)
        self.parent.send(self.topic_id, payload)

    def unregister(self):
        self.parent.node.get_logger().info(f"Removing subscriber: {self.topic}")
        self.sub.destroy()


class SubscriberFactory:
    """
    Knows how to import each msg class and pick the right encoder for it.
    """
    # Map package → encoder; fall back to full CDR serialization
    _encoders: Dict[str, Callable[[Any], bytes]] = {
        'plataforma_msgs/Wheels': lambda m: struct.pack('<fff', m.right, m.left, m.front),
        'std_msgs/UInt16': lambda m: struct.pack('<H',  m.data),
    }

    @classmethod
    def create(cls, parent, topic_info) -> Subscriber:
        pkg, msg_name = topic_info.message_type.split("/")
        if pkg == 'plataforma_msgs':
            pkg = 'movbase2loc_msgs'

        # Dynamically import the message class
        module = importlib.import_module(f"{pkg}.msg")
        msg_cls = getattr(module, msg_name)

        # Pick either the custom encoder or the default CDR one
        encoder = cls._encoders.get(topic_info.message_type)

        return Subscriber(
            parent,
            topic_info,
            msg_cls,
            encoder,
        )
