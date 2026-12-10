import os.path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_mapping(context):
    localization_mode = IfCondition(LaunchConfiguration('localization_mode')).evaluate(context)
    parameters = [
        PathJoinSubstitution([LaunchConfiguration('config_path'), LaunchConfiguration('config_file')]),
        {'use_sim_time': LaunchConfiguration('use_sim_time')},
    ]
    map_file_path = LaunchConfiguration('map_file_path').perform(context)
    if map_file_path:
        parameters.append({'map_file_path': ParameterValue(map_file_path, value_type=str)})
    odometry_parameters = [{
        'odometry_only': localization_mode,
        'publish.odom_tf': ParameterValue(LaunchConfiguration('publish_odom_tf'), value_type=bool),
    }]
    if localization_mode:
        odometry_parameters.append({
            'publish.scan_publish_en': True,
            'publish.scan_bodyframe_pub_en': True,
        })
    nodes = [Node(
        package='fast_lio', executable='fastlio_mapping', output='screen',
        parameters=parameters + odometry_parameters,
        on_exit=Shutdown(reason='FAST-LIO odometry exited') if localization_mode else None,
    )]
    if localization_mode:
        nodes.append(Node(
            package='fast_lio', executable='fastlio_localization', output='screen',
            parameters=parameters, on_exit=Shutdown(reason='FAST-LIO map localization exited'),
        ))
    return nodes


def launch_rviz(context):
    localization_mode = IfCondition(LaunchConfiguration('localization_mode')).evaluate(context)
    return [Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_cfg'), '-f', 'map' if localization_mode else 'odom'],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )]


def generate_launch_description():
    package_path = get_package_share_directory('fast_lio')
    default_config_path = os.path.join(package_path, 'config')
    default_rviz_config_path = os.path.join(
        package_path, 'rviz', 'fastlio.rviz')

    rviz_use = LaunchConfiguration('rviz')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )
    declare_config_path_cmd = DeclareLaunchArgument(
        'config_path', default_value=default_config_path,
        description='Yaml config file path'
    )
    decalre_config_file_cmd = DeclareLaunchArgument(
        'config_file', default_value='mid360.yaml',
        description='Config file'
    )
    declare_map_file_path_cmd = DeclareLaunchArgument(
        'map_file_path', default_value='',
        description='PCD to load in localization mode, or output path for /map_save.'
    )
    declare_localization_mode_cmd = DeclareLaunchArgument(
        'localization_mode', default_value='false',
        description='Run FAST-LIO odometry and a separate PCD localization node.'
    )
    declare_publish_odom_tf_cmd = DeclareLaunchArgument(
        'publish_odom_tf', default_value='true',
        description='Publish FAST-LIO odom to body TF.'
    )
    declare_rviz_cmd = DeclareLaunchArgument(
        'rviz', default_value='false',
        description='Use RViz to monitor results'
    )
    declare_rviz_config_path_cmd = DeclareLaunchArgument(
        'rviz_cfg', default_value=default_rviz_config_path,
        description='RViz config file path'
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_config_path_cmd)
    ld.add_action(decalre_config_file_cmd)
    ld.add_action(declare_map_file_path_cmd)
    ld.add_action(declare_localization_mode_cmd)
    ld.add_action(declare_publish_odom_tf_cmd)
    ld.add_action(declare_rviz_cmd)
    ld.add_action(declare_rviz_config_path_cmd)

    ld.add_action(OpaqueFunction(function=launch_mapping))
    ld.add_action(OpaqueFunction(function=launch_rviz, condition=IfCondition(rviz_use)))

    return ld
