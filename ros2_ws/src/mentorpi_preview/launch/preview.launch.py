"""Choose a scan source and its matching ROS clock. No drivers are started."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SOURCES = {
    'demo': ('/lesson/demo_scan', False),
    'sim': ('/sim/scan', True),
    'bag': ('/scan_raw', True),
    'live': ('/scan_raw', False),
}


def start_preview(context):
    mode = LaunchConfiguration('mode').perform(context)
    topic, sim_time = SOURCES[mode]
    return [Node(
        package='mentorpi_preview', executable='stop_preview',
        remappings=[('scan', topic)],
        parameters=[{'use_sim_time': sim_time}],
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='demo', choices=list(SOURCES)),
        OpaqueFunction(function=start_preview),
    ])
