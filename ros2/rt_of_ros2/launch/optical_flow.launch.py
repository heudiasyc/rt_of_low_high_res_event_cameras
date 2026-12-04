from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import LaunchConfiguration

def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            "enable_visualization", default_value="false"),
        DeclareLaunchArgument(
            "visualization_fps", default_value="30.0"),
        DeclareLaunchArgument(
            "visualization_scale", default_value="0.5"),

        DeclareLaunchArgument(
            'processing_mode',
            default_value='cpu',
            description='Denoising/filling mode: cpu or gpu'
        ),
        DeclareLaunchArgument(
            'distance_processing_mode',
            default_value='cpu',
            description='Distance transform mode: cpu or gpu'
        ),

        # Module 2: Denoising & Filling (CPU/GPU selectable)
        Node(
            package='rt_of_ros2',
            executable='denoising_filling_node',
            name='denoising_filling_node',
            output='screen',
            parameters=[{
                'processing_mode': LaunchConfiguration('processing_mode'),
                'denoising_min_neighbours': 2,
                'filling_min_neighbours': 3,
            }],
        ),

        # Module 3: Distance Transform (CPU/GPU selectable)
        Node(
            package='rt_of_ros2',
            executable='distance_surface_original_node',
            name='distance_surface_original_node',
            output='screen',
            parameters=[{
                'distance_surface_formulation': 'exponential',
                'distance_processing_mode':
                    LaunchConfiguration('distance_processing_mode'),
            }],
        ),

        # Module 4: Optical Flow (GPU)
        Node(
            package='rt_of_ros2',
            executable='optical_flow_gpu_node',
            name='optical_flow_gpu_node',
            output='screen',
            parameters=[{

                "enable_visualization": ParameterValue(
                    LaunchConfiguration("enable_visualization"),
                    value_type=bool),
                "visualization_fps": ParameterValue(
                    LaunchConfiguration("visualization_fps"),
                    value_type=float),
                "visualization_scale": ParameterValue(
                    LaunchConfiguration("visualization_scale"),
                    value_type=float),
            }],
            remappings=[
                ('/distance_surface', '/distance_surface_original'),
            ],
        ),
    ])
