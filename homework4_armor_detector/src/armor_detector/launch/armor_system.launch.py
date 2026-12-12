import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("armor_detector")
    default_shm_xml = os.path.join(pkg_share, "config", "fastdds_shm.xml")
    default_config = os.path.join(pkg_share, "config", "camera_params.yaml")
    default_mock_img = os.path.join(pkg_share, "data", "offline_armor_720x432.jpg")

    shm_profile_env = SetEnvironmentVariable(
        name="FASTRTPS_DEFAULT_PROFILES_FILE",
        value=default_shm_xml,
    )
    camera_arg = DeclareLaunchArgument(
        "camera",
        default_value="hik",
        description="Camera source: hik | mv | mock | none",
    )
    mode_arg = DeclareLaunchArgument(
        "mode",
        default_value="hybrid",
        description="Detection mode: traditional | deep_learning | hybrid",
    )
    config_arg = DeclareLaunchArgument(
        "config_path",
        default_value=default_config,
        description="Path to YAML parameter file",
    )
    exposure_arg = DeclareLaunchArgument(
        "exposure_us",
        default_value="3000.0",
        description="Manual exposure time in us (-1 keeps camera default)",
    )
    gain_arg = DeclareLaunchArgument(
        "gain",
        default_value="8.0",
        description="Manual gain (-1 keeps camera default)",
    )
    mock_image_arg = DeclareLaunchArgument(
        "mock_image",
        default_value=default_mock_img,
        description="Image path used when camera=mock",
    )

    camera_cfg = LaunchConfiguration("camera")

    hik_node = Node(
        package="dual_camera_pkg",
        executable="hik_camera_node",
        name="hik_camera_node",
        output="screen",
        condition=IfCondition(PythonExpression(["'", camera_cfg, "' == 'hik'"])),
        parameters=[{
            "exposure_us": LaunchConfiguration("exposure_us"),
            "gain": LaunchConfiguration("gain"),
            "timer_period_ms": 15,
        }],
    )

    mv_node = Node(
        package="dual_camera_pkg",
        executable="mv_camera_node",
        name="mv_camera_node",
        output="screen",
        condition=IfCondition(PythonExpression(["'", camera_cfg, "' == 'mv'"])),
        parameters=[{
            "exposure_us": LaunchConfiguration("exposure_us"),
            "gain": LaunchConfiguration("gain"),
            "timer_period_ms": 15,
        }],
    )

    mock_node = Node(
        package="armor_detector",
        executable="mock_camera_node",
        name="mock_camera_node",
        output="screen",
        condition=IfCondition(PythonExpression(["'", camera_cfg, "' == 'mock'"])),
        parameters=[{
            "image_path": LaunchConfiguration("mock_image"),
            "fps": 30.0,
        }],
    )

    detector_node = Node(
        package="armor_detector",
        executable="armor_detector_node",
        name="armor_detector_node",
        output="screen",
        parameters=[{
            "config_path": LaunchConfiguration("config_path"),
            "mode": LaunchConfiguration("mode"),
        }],
    )

    return LaunchDescription([
        shm_profile_env,
        camera_arg,
        mode_arg,
        config_arg,
        exposure_arg,
        gain_arg,
        mock_image_arg,
        hik_node,
        mv_node,
        mock_node,
        detector_node,
    ])
