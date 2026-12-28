"""ROS diagnostic_msgs status level normalization across Jazzy Python mappings."""
import operator

def diagnostic_level(value):
    # ROS byte / char fields generate one-byte Python bytes on Jazzy.
    if isinstance(value, (bytes, bytearray, memoryview)):
        if len(value) != 1:
            raise ValueError("DiagnosticStatus.level must be exactly one byte")
        level = bytes(value)[0]
    else:
        level = operator.index(value)
    if level not in (0,1,2,3):
        raise ValueError(f"Invalid DiagnosticStatus.level: {level}")
    return level
