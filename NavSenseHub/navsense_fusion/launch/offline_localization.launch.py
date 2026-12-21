from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    calibration_file = LaunchConfiguration("wheel_calibration_file")
    ekf_config = PathJoinSubstitution(
        [FindPackageShare("navsense_fusion"), "config", "ekf.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "wheel_calibration_file",
                description="JSON containing m_per_pulse and track_width_m",
            ),
            Node(
                package="navsense_fusion",
                executable="wheel_odometry",
                name="wheel_odometry",
                output="screen",
                parameters=[
                    {
                        "calibration_file": calibration_file,
                        "use_sim_time": True,
                    }
                ],
            ),
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                output="screen",
                parameters=[ekf_config],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="base_to_imu",
                arguments=[
                    "--x", "0",
                    "--y", "0",
                    "--z", "0",
                    "--qx", "0",
                    "--qy", "-0.7071067811865476",
                    "--qz", "0",
                    "--qw", "0.7071067811865476",
                    "--frame-id", "base_link",
                    "--child-frame-id", "imu",
                ],
                output="screen",
            ),
        ]
    )
