import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    det_share = get_package_share_directory("armor_detector")
    pose_share = get_package_share_directory("armor_pose_solver")

    default_shm_xml = os.path.join(det_share, "config", "fastdds_shm.xml")
    default_det_cfg = os.path.join(det_share, "config", "camera_params.yaml")
    default_mock_img = os.path.join(det_share, "data", "offline_armor_720x432.jpg")
    default_cam_yml = os.path.join(pose_share, "config", "camera.yml")
    default_pose_cfg = os.path.join(pose_share, "config", "pose_params.yaml")

    shm_env = SetEnvironmentVariable(name="FASTRTPS_DEFAULT_PROFILES_FILE", value=default_shm_xml)

    camera_arg = DeclareLaunchArgument("camera", default_value="hik", description="hik | mv | mock | none")
    mode_arg = DeclareLaunchArgument("mode", default_value="hybrid", description="traditional | deep_learning | hybrid")
    det_cfg_arg = DeclareLaunchArgument("det_config", default_value=default_det_cfg)
    cam_yml_arg = DeclareLaunchArgument("camera_yaml", default_value=default_cam_yml)
    pose_cfg_arg = DeclareLaunchArgument("pose_config", default_value=default_pose_cfg)
    exposure_arg = DeclareLaunchArgument("exposure_us", default_value="3000.0")
    gain_arg = DeclareLaunchArgument("gain", default_value="8.0")
    reverse_xy_arg = DeclareLaunchArgument("reverse_xy", default_value="false")
    workers_arg = DeclareLaunchArgument("worker_threads", default_value="4")
    mock_img_arg = DeclareLaunchArgument("mock_image", default_value=default_mock_img)

    cam_cfg = LaunchConfiguration("camera")

    hik_node = Node(
        package="dual_camera_pkg",
        executable="hik_camera_node",
        name="hik_camera_node",
        output="screen",
        condition=IfCondition(PythonExpression(["'", cam_cfg, "' == 'hik'"])),
        parameters=[{
            "exposure_us": LaunchConfiguration("exposure_us"),
            "gain": LaunchConfiguration("gain"),
            "reverse_xy": LaunchConfiguration("reverse_xy"),
        }],
    )

    mv_node = Node(
        package="dual_camera_pkg",
        executable="mv_camera_node",
        name="mv_camera_node",
        output="screen",
        condition=IfCondition(PythonExpression(["'", cam_cfg, "' == 'mv'"])),
        parameters=[{
            "exposure_us": LaunchConfiguration("exposure_us"),
            "gain": LaunchConfiguration("gain"),
            "reverse_xy": LaunchConfiguration("reverse_xy"),
        }],
    )

    mock_node = Node(
        package="armor_detector",
        executable="mock_camera_node",
        name="mock_camera_node",
        output="screen",
        condition=IfCondition(PythonExpression(["'", cam_cfg, "' == 'mock'"])),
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
            "config_path": LaunchConfiguration("det_config"),
            "mode": LaunchConfiguration("mode"),
            "worker_threads": LaunchConfiguration("worker_threads"),
        }],
    )

    pose_node = Node(
        package="armor_pose_solver",
        executable="armor_pose_node",
        name="armor_pose_node",
        output="screen",
        parameters=[{
            "camera_yaml": LaunchConfiguration("camera_yaml"),
            "pose_config": LaunchConfiguration("pose_config"),
        }],
    )

    return LaunchDescription([
        shm_env,
        camera_arg,
        mode_arg,
        det_cfg_arg,
        cam_yml_arg,
        pose_cfg_arg,
        exposure_arg,
        gain_arg,
        reverse_xy_arg,
        workers_arg,
        mock_img_arg,
        hik_node,
        mv_node,
        mock_node,
        detector_node,
        pose_node,
    ])
