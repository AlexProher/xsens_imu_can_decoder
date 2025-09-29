from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="uha_imu_zoe_can",
                executable="imu_can_interface",
                name="imu_can_interface_uha",
                remappings=[
                    ("/to_can_bus", "/imu/can_rx"),
                    ("/from_can_bus", "/imu/can_tx"),
                ],
                parameters=[
                    {
                        "control_loop_rate_hz": 100,
                        "callback_parameters": False,
                        "security": True,
                        "decode": True,
                        "encode": False,
                    }
                ],
            ),

            Node(
                package="uha_imu_zoe_can",
                executable="imu_node",
                name="imu_node"
            )
        ]
    )
