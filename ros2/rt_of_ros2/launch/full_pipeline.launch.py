from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            "enable_visualization", default_value="false"),
        DeclareLaunchArgument(
            "visualization_fps", default_value="30.0"),
        DeclareLaunchArgument(
            "visualization_scale", default_value="0.5"),

        DeclareLaunchArgument(
            "accumulation_window_ms",
            default_value="15",
        ),

        DeclareLaunchArgument(
            "processing_mode",
            default_value="gpu",
        ),

        DeclareLaunchArgument(
            "distance_processing_mode",
            default_value="gpu",
        ),

        # 1. Events Accumulation
        Node(
            package="rt_of_ros2",
            executable="events_accumulation_node",
            name="events_accumulation_node",
            output="screen",
            parameters=[{
                "accumulation_window_ms":
                    LaunchConfiguration("accumulation_window_ms"),
                "input_topic":
                    "/prophesee/camera/cd_events_buffer",
                "output_topic": "/edge_image",
            }],
        ),

        # 2. Denoising & Filling
        Node(
            package="rt_of_ros2",
            executable="denoising_filling_node",
            name="denoising_filling_node",
            output="screen",
            parameters=[{
                "processing_mode":
                    LaunchConfiguration("processing_mode"),
                "denoising_min_neighbours": 2,
                "filling_min_neighbours": 3,
            }],
        ),

        # 3. Distance Transform
        Node(
            package="rt_of_ros2",
            executable="distance_surface_original_node",
            name="distance_surface_original_node",
            output="screen",
            parameters=[{
                "distance_processing_mode":
                    LaunchConfiguration(
                        "distance_processing_mode"
                    ),
                "distance_surface_formulation":
                    "exponential",
            }],
        ),

        # 4. Optical Flow
        Node(
            package="rt_of_ros2",
            executable="optical_flow_gpu_node",
            name="optical_flow_gpu_node",
            output="screen",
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
                (
                    "/distance_surface",
                    "/distance_surface_original",
                ),
            ],
        ),
    ])
