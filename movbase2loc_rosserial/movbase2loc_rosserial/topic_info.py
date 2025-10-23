import struct
import array
from dataclasses import dataclass
from typing import ClassVar

class TopicInfo:
    # Special topic_ids
    ID_PUBLISHER: ClassVar[int] = 0
    ID_SUBSCRIBER: ClassVar[int] = 1
    ID_SERVICE_SERVER: ClassVar[int] = 2
    ID_SERVICE_CLIENT: ClassVar[int] = 4
    ID_PARAMETER_REQUEST: ClassVar[int] = 6
    ID_LOG: ClassVar[int] = 7
    ID_TIME: ClassVar[int] = 10
    ID_TX_STOP: ClassVar[int] = 11

    topic_id: int
    topic_name: str
    message_type: str
    md5sum: str
    buffer_size: int

    def __str__(self):
        return (
            f"TopicInfo(\n"
            f"  topic_id={self.topic_id},\n"
            f"  topic_name='{self.topic_name}',\n"
            f"  message_type='{self.message_type}',\n"
            f"  md5sum='{self.md5sum}',\n"
            f"  buffer_size={self.buffer_size}\n"
            f")"
        )

def read_uint16(byte_data, offset):
    value = struct.unpack_from('<H', byte_data, offset)[0]
    offset += 2
    return value, offset

def read_int32(byte_data, offset):
    value = struct.unpack_from('<i', byte_data, offset)[0]
    offset += 4
    return value, offset

def read_string(byte_data, offset):
    str_length = struct.unpack_from('<I', byte_data, offset)[0]
    offset += 4
    string = byte_data[offset:offset + str_length].decode('utf-8')
    offset += str_length
    return string, offset

def deserialize_topic_info(byte_data):
    offset = 0
    # Read topic_id
    topic_id, offset = read_uint16(byte_data, offset)
    # Read topic_name
    topic_name, offset = read_string(byte_data, offset)
    # Read message_type
    message_type, offset = read_string(byte_data, offset)
    # Read md5sum
    md5sum, offset = read_string(byte_data, offset)
    # Read buffer_size
    buffer_size, offset = read_int32(byte_data, offset)
    
    ros2_msg = TopicInfo()
    ros2_msg.topic_id = topic_id
    ros2_msg.topic_name = topic_name
    ros2_msg.message_type = message_type
    ros2_msg.md5sum = md5sum
    ros2_msg.buffer_size = buffer_size

    return ros2_msg

