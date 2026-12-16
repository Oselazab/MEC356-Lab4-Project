"""MEC356 Lab 4: image publisher + detection node (+ viewer).

    ros2 launch mec356_vision lab4.launch.py                       # demo video, boxes, rqt_image_view
    ros2 launch mec356_vision lab4.launch.py mode:=face source:=0  # webcam, faces
    ros2 launch mec356_vision lab4.launch.py mode:=face source:=$HOME/face.mp4 viewer:=rviz

Arguments
  mode      face | box
  source    video file, camera index or stream URL ('' = shipped box demo video)
  fps       publish rate, 0 = the video's own rate
  loop      loop a video file
  width, height   resize frames (0 = native)
  hfov_deg  camera horizontal field of view, for /camera_info and the pose bonus
  real_width_m    real object width for range, 0 = 0.15 m face / 0.10 m box
  viewer    rqt | rviz | none
  record    true = also run detection_recorder into output_dir
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('mec356_vision'))
    arg = LaunchConfiguration

    args = [
        DeclareLaunchArgument('mode', default_value='box', choices=['face', 'box']),
        DeclareLaunchArgument('source', default_value=''),
        DeclareLaunchArgument('fps', default_value='0.0'),
        DeclareLaunchArgument('loop', default_value='true'),
        DeclareLaunchArgument('width', default_value='0'),
        DeclareLaunchArgument('height', default_value='0'),
        DeclareLaunchArgument('hfov_deg', default_value='60.0'),
        DeclareLaunchArgument('real_width_m', default_value='0.0'),
        DeclareLaunchArgument('viewer', default_value='rqt', choices=['rqt', 'rviz', 'none']),
        DeclareLaunchArgument('record', default_value='false'),
        DeclareLaunchArgument('output_dir', default_value='lab4_output'),
        DeclareLaunchArgument('duration_s', default_value='0.0'),
    ]

    publisher = Node(
        package='mec356_vision', executable='image_publisher', name='image_publisher',
        output='screen',
        parameters=[{
            'source': ParameterValue(arg('source'), value_type=str),
            'fps': ParameterValue(arg('fps'), value_type=float),
            'loop': ParameterValue(arg('loop'), value_type=bool),
            'width': ParameterValue(arg('width'), value_type=int),
            'height': ParameterValue(arg('height'), value_type=int),
            'hfov_deg': ParameterValue(arg('hfov_deg'), value_type=float),
        }])

    detector = Node(
        package='mec356_vision', executable='detection_node', name='detection_node',
        output='screen',
        parameters=[{
            'mode': ParameterValue(arg('mode'), value_type=str),
            'hfov_deg': ParameterValue(arg('hfov_deg'), value_type=float),
            'real_width_m': ParameterValue(arg('real_width_m'), value_type=float),
        }])

    # Camera 0.5 m above the world origin looking along +x (optical z forward),
    # so RViz2 shows the estimated poses in front of it.
    camera_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', name='camera_tf',
        arguments=['--x', '0', '--y', '0', '--z', '0.5',
                   '--roll', '-1.5707963', '--pitch', '0', '--yaw', '-1.5707963',
                   '--frame-id', 'world', '--child-frame-id', 'camera_optical_frame'])

    rqt = Node(
        package='rqt_image_view', executable='rqt_image_view', name='image_view',
        arguments=['/image_with_detection'],
        condition=IfCondition(EqualsSubstitution(arg('viewer'), 'rqt')))

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        arguments=['-d', str(share / 'config' / 'lab4.rviz')],
        condition=IfCondition(EqualsSubstitution(arg('viewer'), 'rviz')))

    recorder = Node(
        package='mec356_vision', executable='detection_recorder', name='detection_recorder',
        output='screen',
        parameters=[{
            'output_dir': ParameterValue(arg('output_dir'), value_type=str),
            'duration_s': ParameterValue(arg('duration_s'), value_type=float),
        }],
        condition=IfCondition(arg('record')))

    return LaunchDescription(args + [publisher, detector, camera_tf, rqt, rviz, recorder])
