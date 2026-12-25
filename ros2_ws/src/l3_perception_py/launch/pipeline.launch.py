"""Diagnostic pipeline; external RGB-D input and real TF by default."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def arg(name, default, description):
        return DeclareLaunchArgument(name, default_value=default, description=description)

    def value(name, kind):
        return ParameterValue(LaunchConfiguration(name), value_type=kind)

    clock = {'use_sim_time': value('use_sim_time', bool)}
    return LaunchDescription([
        arg('queue_size', '10', 'Exact synchronization queue size'),
        arg('watchdog_timeout_ms', '400', 'Steady clock stream timeout'),
        arg('max_data_age_ms', '1000', 'Ingress freshness limit; 0 disables'),
        arg('future_tolerance_ms', '20', 'Allowed future timestamp offset'),
        arg('use_sim_time', 'false', 'Use externally supplied ROS clock'),
        arg('sync_use_sim_time', LaunchConfiguration('use_sim_time'),
            'Override synchronizer clock; defaults to use_sim_time'),
        arg('visualize', 'false', 'Enable diagnostic cloud and marker publisher'),
        arg('demo_tf', 'false', 'Synthetic calibration ONLY; never use on hardware'),
        Node(package='l3_perception_py', executable='rgbd_synchronizer',
             output='screen', parameters=[{'use_sim_time': value('sync_use_sim_time', bool)}, {
                 'queue_size': value('queue_size', int),
                 'watchdog_timeout_ms': value('watchdog_timeout_ms', int)}]),
        Node(package='l3_perception_py', executable='perception_node',
             output='screen', parameters=[clock, {
                 'max_data_age_ms': value('max_data_age_ms', int),
                 'future_tolerance_ms': value('future_tolerance_ms', int)}]),
        Node(package='l3_perception_cpp', executable='coordinate_transformer_cpp',
             output='screen', parameters=[clock]),
        Node(package='l3_perception_py', executable='diagnostic_visualizer',
             output='screen', condition=IfCondition(LaunchConfiguration('visualize')),
             parameters=[clock, {'max_data_age_ms': value('max_data_age_ms', int),
                                 'future_tolerance_ms': value('future_tolerance_ms', int)}]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='l3_demo_static_tf', output='screen', parameters=[clock],
             condition=IfCondition(LaunchConfiguration('demo_tf')),
             arguments=['--x', '0.3', '--y', '-0.1', '--z', '0.8',
                        '--qx', '-0.5', '--qy', '0.5', '--qz', '-0.5', '--qw', '0.5',
                        '--frame-id', 'base_link', '--child-frame-id', 'camera_optical_frame']),
    ])
