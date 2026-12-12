from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    planner = LaunchConfiguration("planner")
    return LaunchDescription(
        [
            DeclareLaunchArgument("planner", default_value="astar", description="astar | dijkstra | rrt*"),
            Node(package="mine_sim_ros", executable="vehicle_sim_node", name="vehicle_sim", output="screen"),
            Node(package="mine_sim_ros", executable="planner_node", name="planner", output="screen",
                 parameters=[{"planner": planner}]),
            Node(package="mine_sim_ros", executable="controller_node", name="controller", output="screen"),
        ]
    )
