from launch import LaunchDescription 
from launch.actions import DeclareLaunchArgument 
from launch.substitutions import LaunchConfiguration 
from launch_ros.actions import Node

from launch.actions import RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown

def generate_launch_description():

    left_video = LaunchConfiguration('left_video')
    right_video = LaunchConfiguration('right_video')
    playback_fps = LaunchConfiguration('playback_fps')
    buffer_size = LaunchConfiguration('buffer_size')
    start_frame = LaunchConfiguration('start_frame')

    stereo_vision = Node(
        package='stereo_pipeline',
        executable='stereo_vision_node',
        name='stereo_vision_node',
        output='screen',
        parameters=[{
            'left_topic': '/stereo/left/image_raw',
            'right_topic': '/stereo/right/image_raw',
            'heatmap_topic': '/stereo/heatmap',
            'disparity_topic': '/stereo/disparity',
        }],
    )

    video_output = Node(
        package='stereo_pipeline',
        executable='write_video_file_output_node',
        name='write_video_file_output_node',
        output='screen',
    )

    replay_input = Node(
        package='stereo_pipeline',
        executable='replay_video_file_input_node',
        name='replay_video_file_input_node',
        output='screen',
        parameters=[{
            'left_video_path': left_video,
            'right_video_path': right_video,
            'playback_fps': playback_fps,
            'buffer_size': buffer_size,
            'start_frame': start_frame,
            'reliable_qos': True,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('left_video'),
        DeclareLaunchArgument('right_video'),
        DeclareLaunchArgument('playback_fps', default_value='30.0'),
        DeclareLaunchArgument('buffer_size', default_value='8'),
        DeclareLaunchArgument('start_frame', default_value='0'),

        stereo_vision,
        video_output,
        replay_input,

        RegisterEventHandler(
            OnProcessExit(
                target_action=replay_input,
                on_exit=[
                    EmitEvent(event=Shutdown(
                        reason='Stereo replay completed.'
                    ))
                ],
            )
        ),
    ])