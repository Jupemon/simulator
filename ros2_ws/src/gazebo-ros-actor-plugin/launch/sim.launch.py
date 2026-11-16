#!/usr/bin/env python3
import os
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def get_executable_path(command):
    path = shutil.which(command)
    if path.lower().endswith('.bat'):
        return os.path.splitext(path)[0]
    return path


def generate_launch_description():
    pkg_gazebo_ros_actor_plugin = get_package_share_directory('gazebo_ros_actor_plugin')
    world_file = os.path.join(pkg_gazebo_ros_actor_plugin, 'config', 'worlds', 'move_actor.world')

    verbose_arg = DeclareLaunchArgument(
        'verbose', default_value='True', description='Enable verbose mode for Gazebo'
    )
    headless_arg = DeclareLaunchArgument(
        'headless', default_value='False', description='Enable headless mode for Gazebo'
    )
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=world_file,
        description='Gazebo world file to load'
    )
    world = LaunchConfiguration('world')
    verbose = LaunchConfiguration('verbose')
    headless = LaunchConfiguration('headless')

    def launch_gz(context, *args, **kwargs):
        world_path = world.perform(context)
        gz_args = f"{world_path} -r"
        if str(verbose.perform(context)) == "True":
            gz_args += " -v"
        if str(headless.perform(context)) == "True":
            gz_args += " -s"

        exec = "ruby " + get_executable_path("gz") + " sim"
        env = dict(os.environ)
        actor_share = get_package_share_directory('gazebo_ros_actor_plugin')
        resource_paths = [
            os.environ.get("GZ_SIM_RESOURCE_PATH", default=""),
            os.path.join(actor_share, "config/moonwalk"),
            os.path.join(actor_share, "config/skins"),
        ]
        model_path = os.environ.get("OULU_MODEL_PATH")
        if model_path:
            resource_paths.append(model_path)
        env["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join(resource_paths)
        env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = os.environ.get(
            "GZ_SIM_SYSTEM_PLUGIN_PATH", default=""
        ) + os.pathsep + os.path.join(
            os.path.dirname(os.path.dirname(actor_share)), 'lib'
        )

        return [
            ExecuteProcess(
                cmd=[exec, gz_args, "--force-version", "8"],
                name="gazebo",
                output="screen",
                additional_env=env,
                shell=True,
            )
        ]

    gazebo = OpaqueFunction(function=launch_gz)

    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/cmd_path@geometry_msgs/msg/PoseArray@gz.msgs.Pose_V',
            '/walker/pose@geometry_msgs/msg/Pose[gz.msgs.Pose'
        ],
        output='screen'
    )

    return LaunchDescription([
        verbose_arg,
        headless_arg,
        world_arg,
        gazebo,
        ros_gz_bridge
    ])


if __name__ == '__main__':
    generate_launch_description()
