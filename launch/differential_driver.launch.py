from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from ament_index_python.packages import get_package_share_directory
from launch.actions import ExecuteProcess
import os

def generate_launch_description(): 

   #FILE PATHS============================
   package_dir = get_package_share_directory('differential_driver')
   parameter_file_path = os.path.join(package_dir, 'config', 'differential_driver.yaml')
   rviz_config_path = os.path.join(package_dir, 'config', 'differential_driver.rviz')
   print("parameter_file_path: ", parameter_file_path)
   print("rviz_config_path: ", rviz_config_path)

   entities = []
   #LAUNCH ARGS===========================
   entities.append(DeclareLaunchArgument(name='enable_rviz',
   description='start rviz with provided config file',
   default_value='true'))

   #NODES
   entities.append(Node(name='differential_driver',
   executable='differential_driver.py',
   package='differential_driver',
   parameters=[parameter_file_path],
   output='screen' ))

   entities.append(Node(name='rviz2',
   executable='rviz2',
   package='rviz2',
   arguments=['-d', rviz_config_path],
   condition=IfCondition(LaunchConfiguration('enable_rviz')),
   output='screen'))
   

   return LaunchDescription(entities)




   # entities.append(Node(executable='executale_name'
   # package='package_name',
   # name='node_name',
   # namespace='',
   # parameters=[parameter_file_path, {'additional_param': 'value'}],
   # condition=IfCondition(LaunchConfiguration('some_launch_arg')),
   # remappings = [('input_topic', 'output_topic')],
   # arguments=['--ros-args', '--log-level', 'info']
   # output='screen'))
   # ))
