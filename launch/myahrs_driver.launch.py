from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch_ros.substitutions import FindPackageShare
import os
import xacro
import tempfile


def generate_launch_description():

    use_rviz_arg = DeclareLaunchArgument('use_rviz', default_value='true')
    port_arg = DeclareLaunchArgument('port', default_value='/dev/ttyACM0')
    baud_arg = DeclareLaunchArgument('baudrate', default_value='115200')
    kwj_navigation2_pkg = get_package_share_directory('kwj_navigation2')

    use_rviz = LaunchConfiguration('use_rviz')
    port = LaunchConfiguration('port')
    baudrate = LaunchConfiguration('baudrate')

    rviz_config_file = os.path.join(kwj_navigation2_pkg, 'rviz', 'default.rviz')


    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen',
        condition=IfCondition(use_rviz)  
    )

    myahrs_node = Node(
        package='myahrs_driver',
        executable='myahrs_driver',
        name='myahrs_driver',
        output='screen',
        parameters=[{
            'port':port,
            'baud_rate':baudrate 
        }]
    )

    # Launch Description 
    ld = LaunchDescription()

    #ld.add_action(use_rviz_arg)
    ld.add_action(port_arg)
    ld.add_action(baud_arg)
    ld.add_action(myahrs_node)
    #ld.add_action(rviz_node)

    return ld
