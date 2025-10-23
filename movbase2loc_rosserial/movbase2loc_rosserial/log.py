import struct
from typing import ClassVar

class Log:
    # Log levels (same as rosserial_msgs/Log)
    ROSDEBUG: ClassVar[int] = 0
    INFO:     ClassVar[int] = 1
    WARN:     ClassVar[int] = 2
    ERROR:    ClassVar[int] = 3
    FATAL:    ClassVar[int] = 4

    level: int
    msg:   str

    def __str__(self):
        level_names = {
            Log.ROSDEBUG: "DEBUG",
            Log.INFO:     "INFO",
            Log.WARN:     "WARN",
            Log.ERROR:    "ERROR",
            Log.FATAL:    "FATAL",
        }
        name = level_names.get(self.level, f"UNKNOWN({self.level})")
        return f"<Log level={name} msg=\"{self.msg}\">"

    def deserialize(self, byte_data: bytes) -> None:
        """
        Fill in self.level and self.msg by deserializing from a raw byte buffer.
        Expected format: [level:uint8][msg_length:uint32 little-endian][msg_bytes…]
        
        Handles malformed messages from LaunchPad firmware gracefully.
        """
        offset = 0

        # Validate minimum buffer size
        if len(byte_data) < 1 + 4:
            # Try to extract what we can for debugging
            if len(byte_data) >= 5:
                # Try to decode as simple string message
                try:
                    self.level = Log.INFO
                    self.msg = byte_data[5:].decode('utf-8', errors='replace')
                    return
                except:
                    pass
            
            self.level = Log.WARN
            self.msg = f"Malformed log message (too short): {byte_data.hex()}"
            return

        # 1) Read 1 byte for 'level'
        try:
            self.level = struct.unpack_from('<B', byte_data, offset)[0]
            offset += 1
        except struct.error:
            self.level = Log.WARN
            self.msg = f"Failed to read log level: {byte_data.hex()}"
            return

        # 2) Read next bytes for the string length
        # Try 16-bit length first (LaunchPad firmware format)
        if len(byte_data) >= offset + 2:
            try:
                msg_len_16 = struct.unpack_from('<H', byte_data, offset)[0]
                # Check if this makes sense with available data
                if msg_len_16 <= len(byte_data) - offset - 2 and msg_len_16 < 1000:
                    msg_len = msg_len_16
                    offset += 2
                else:
                    # Fall back to 32-bit length
                    if len(byte_data) >= offset + 4:
                        msg_len = struct.unpack_from('<I', byte_data, offset)[0]
                        offset += 4
                    else:
                        self.level = Log.WARN
                        self.msg = f"Insufficient data for length field: {byte_data.hex()}"
                        return
            except struct.error:
                self.level = Log.WARN
                self.msg = f"Failed to read message length: {byte_data.hex()}"
                return
        else:
            self.level = Log.WARN
            self.msg = f"Buffer too short for length field: {byte_data.hex()}"
            return

        # Sanity check: message length should be reasonable
        if msg_len > 10000:  # Arbitrary but reasonable limit
            # Likely corrupted length field - try alternative parsing
            try:
                # LaunchPad might be sending: [level][len_low][len_high][0][0][message...]
                # Try reading as 16-bit length instead
                offset = 1  # Reset to after level
                msg_len_16 = struct.unpack_from('<H', byte_data, offset)[0]
                offset += 2
                
                if msg_len_16 <= len(byte_data) - offset and msg_len_16 < 1000:
                    # Skip any padding bytes (common in embedded systems)
                    while offset < len(byte_data) and byte_data[offset] == 0:
                        offset += 1
                    
                    remaining_bytes = len(byte_data) - offset
                    actual_msg_len = min(msg_len_16, remaining_bytes)
                    
                    if actual_msg_len > 0:
                        msg_bytes = byte_data[offset:offset + actual_msg_len]
                        self.msg = msg_bytes.decode('utf-8', errors='replace')
                        return
            except:
                pass
            
            # If all parsing attempts fail, create a safe fallback
            self.level = Log.WARN
            self.msg = f"Corrupted log message (len={msg_len}): {byte_data.hex()}"
            return

        # 3) Validate total expected length
        expected_total = offset + msg_len
        if len(byte_data) < expected_total:
            # Try to extract partial message using available bytes
            available_msg_bytes = len(byte_data) - offset
            if available_msg_bytes > 0:
                try:
                    # Use the actual available bytes, not the declared length
                    actual_msg_len = min(msg_len, available_msg_bytes)
                    partial_msg = byte_data[offset:offset + actual_msg_len].decode('utf-8', errors='replace')
                    self.msg = partial_msg  # Don't mark as partial if it's complete
                    return
                except:
                    pass
            
            # Only warn if we truly can't extract anything useful
            self.level = Log.WARN
            self.msg = f"Truncated log message: expected {expected_total} bytes, got {len(byte_data)}"
            return

        # 4) Extract the message string
        try:
            msg_bytes = byte_data[offset:offset + msg_len]
            self.msg = msg_bytes.decode('utf-8', errors='replace')
        except Exception as e:
            self.level = Log.WARN
            self.msg = f"Failed to decode log message: {e} (data: {byte_data.hex()})"
