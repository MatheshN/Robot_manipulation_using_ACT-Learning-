import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_ur_sim = get_package_share_directory("ur_simulation_gz")
    pkg_ur5_ctrl = get_package_share_directory("ur5_controller")
    pkg_act = get_package_share_directory("ur5_act_policy")

    world_path = os.path.join(pkg_act, "worlds", "ur5_act_world.sdf")
    urdf_path = os.path.join(pkg_ur5_ctrl, "urdf", "ur5_with_gripper.urdf.xacro")
    ctrl_path = os.path.join(pkg_ur5_ctrl, "config", "ur5_gripper_controllers.yaml")

    ur_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ur_sim, "launch", "ur_sim_control.launch.py")
        ),
        launch_arguments={
            "ur_type": "ur5",
            "world_file": world_path,
            "description_file": urdf_path,
            "controllers_file": ctrl_path,
            "initial_joint_controller": "joint_trajectory_controller",
            "launch_rviz": "false",
        }.items(),
    )

    gripper_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    camera_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/overhead_camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/overhead_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
        ],
        output="screen",
    )

    return LaunchDescription([ur_sim, gripper_spawner, camera_bridge])
