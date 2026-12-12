from dataclasses import dataclass

from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor, ParameterType, FloatingPointRange, IntegerRange

# Maximum position amplitude of the finger in meter
FIXED_MAX_TRAVEL_M = 0.040683074951171875

@dataclass
class GripperConfig:

    gateway_ip: str
    max_travel_m: float
    joint_name: str
    poll_rate_hz: float

    @classmethod
    def declare_node_parameters(cls, node: Node):

        # Parameter values fixed in runtime
        node.declare_parameters(
            namespace="",
            parameters=[
                (
                    "gateway_ip",
                    "192.168.1.252",
                    ParameterDescriptor(
                        description="IP adress of the TURCK Master Module controlling the gripper",
                        read_only=True
                    ),
                ),
                (
                    "max_travel_m",
                    FIXED_MAX_TRAVEL_M,
                    ParameterDescriptor(
                        description="Maximum position amplitude of the finger in meter",
                        read_only=True
                    ),
                )
            ],
            ignore_override=True
        )

        # Parameter values configurable in runtime
        node.declare_parameters(
            namespace="",
            parameters=[
                (
                    "joint_name",
                    "egh80_finger_joint",
                    ParameterDescriptor(
                        type=ParameterType.PARAMETER_STRING
                    ),
                ),
                (
                    "poll_rate_hz",
                    10.0,
                    ParameterDescriptor(
                        description="Rate in Hz for polling and publishing hardware diagnostics",
                        type=ParameterType.PARAMETER_DOUBLE,
                        additional_constraints="Hz between 1.0 and 100.0 with min step 1.0",
                        floating_point_range=[
                            FloatingPointRange(from_value=1.0, to_value=100.0, step=1.0)]
                    ),
                )
            ]
        )

    @classmethod
    def from_node(cls, node: Node):
        config = cls(
             gateway_ip=node.get_parameter("gateway_ip").value,
             max_travel_m=node.get_parameter("max_travel_m").value,
             joint_name=node.get_parameter("joint_name").value,
             poll_rate_hz=node.get_parameter("poll_rate_hz").value
        )
        return config

    def validate(self):
        if self.max_travel_m != FIXED_MAX_TRAVEL_M:
            raise ValueError(f"max_travel_m must be exact {FIXED_MAX_TRAVEL_M}")
