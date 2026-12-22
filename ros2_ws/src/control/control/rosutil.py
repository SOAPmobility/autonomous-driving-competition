"""노드 공통: 파라미터 선언/읽기, QoS."""
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy

SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    durability=QoSDurabilityPolicy.VOLATILE,
    depth=1,
)
CMD_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    history=QoSHistoryPolicy.KEEP_LAST,
    durability=QoSDurabilityPolicy.VOLATILE,
    depth=1,
)

_DYN = ParameterDescriptor(dynamic_typing=True)


def declare_all(node, defaults):
    for k, v in defaults.items():
        node.declare_parameter(k, v, _DYN)
    return lambda key: node.get_parameter(key).value
