"""ros2 launch airboat_sim sim.launch.py [model:=airboat|airboat_bidir|airboat_lidar|airboat_bidir_lidar]"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    sim = Path(get_package_share_directory("airboat_sim"))
    models = str(Path(get_package_share_directory("airboat_description")) / "models")
    gz_launch = Path(get_package_share_directory("ros_gz_sim")) / "launch" / "gz_sim.launch.py"
    model = LaunchConfiguration("model")
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value="airboat"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_launch)),
            launch_arguments={"gz_args": f"-r {sim / 'worlds' / 'hodeidah_winter.sdf'}"}.items()),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-file", PathJoinSubstitution([models, model, "model.sdf"]),
                        "-name", "airboat", "-z", "-0.0445"]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": str(sim / "config" / "ros_gz_bridge.yaml")}]),
        Node(package="airboat_sim", executable="air_thrust_node.py", output="screen",
             parameters=[{"use_sim_time": True}]),
    ])
