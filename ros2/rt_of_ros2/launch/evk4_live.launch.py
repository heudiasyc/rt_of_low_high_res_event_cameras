from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    window = LaunchConfiguration('accumulation_window_ms')
    input_topic = LaunchConfiguration('input_topic')

    enable_vis = LaunchConfiguration('enable_visualization')
    vis_fps = LaunchConfiguration('visualization_fps')
    vis_scale = LaunchConfiguration('visualization_scale')

    return LaunchDescription([

        DeclareLaunchArgument(
            'enable_visualization',
            default_value='false'
        ),

        DeclareLaunchArgument(
            'visualization_fps',
            default_value='30.0'
        ),

        DeclareLaunchArgument(
            'visualization_scale',
            default_value='0.5'
        ),


        DeclareLaunchArgument(
            'accumulation_window_ms',
            default_value='15'
        ),

        DeclareLaunchArgument(
            'input_topic',
            default_value='/event_camera/events'
        ),

        # 0. EVK4 camera driver
        Node(
            package='metavision_driver',
            executable='driver_node',
            name='event_camera',
            output='screen',
            parameters=[{
                'use_multithreading': True,
                'send_queue_size': 1,
                'statistics_print_interval': 2.0,
                'bias_file': '',
                'camerainfo_url': '',
                'frame_id': 'event_camera',
                'serial': '',
                'erc_mode': 'disabled',
                'trail_filter': False,
                'trail_filter_type': 'stc_cut_trail',
                'trail_filter_threshold': 5000,
                'trigger_in_mode': 'external',
                'event_message_time_threshold': 0.001,
            }]
        ),

        # 1. Events accumulation
        Node(
            package='rt_of_ros2',
            executable='evk4_edges_node',
            output='screen', arguments=['--ros-args', '--log-level', 'warn'],
            parameters=[{
                'input_topic': input_topic,
                'accumulation_window_ms':
                    ParameterValue(window, value_type=int)
            }]
        ),

        # 2. Denoising and filling
        Node(
            package='rt_of_ros2',
            executable='denoising_filling_node',
            output='screen', arguments=['--ros-args', '--log-level', 'warn'],
            parameters=[{
                'processing_mode': 'gpu',
                'denoising_min_neighbours': 2,
                'filling_min_neighbours': 3
            }]
        ),

        # 3. Distance transform
        Node(
            package='rt_of_ros2',
            executable='distance_surface_original_node',
            output='screen', arguments=['--ros-args', '--log-level', 'warn'],
            parameters=[{
                'distance_processing_mode': 'gpu',
                'distance_surface_formulation': 'exponential'
            }]
        ),

        # 4. Optical flow
        Node(
            package='rt_of_ros2',
            executable='optical_flow_gpu_node',
            output='screen', arguments=['--ros-args', '--log-level', 'warn'],
            remappings=[
                ('/distance_surface',
                 '/distance_surface_original')
            ],
            parameters=[{
                'pyramidal_flow_levels': 3,

                'enable_visualization':
                    ParameterValue(enable_vis, value_type=bool),

                'visualization_fps':
                    ParameterValue(vis_fps, value_type=float),

                'visualization_scale':
                    ParameterValue(vis_scale, value_type=float),

                'max_flow': 15.0,
                'gammas': [500.0, 500.0, 500.0],
                'smooth_iterations': [20, 20, 20]
            }]
        )
    ])
