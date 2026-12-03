
# USAGE: ros2 launch odin_ros_driver odin1_ros2.launch.py
import os
import yaml 
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():

    # Create launch description
    ld = LaunchDescription()

    pkg_name = "odin_ros_driver"

    this_pkg_path = get_package_share_directory(pkg_name)
    
    # #{ config

    config = LaunchConfiguration('config')

    ld.add_action(DeclareLaunchArgument(
        'config',
        default_value=os.path.join(this_pkg_path, 'config', 'control_command.yaml'),
        description='Path to the default config YAML file'
    ))

    # #} end of config

    # #{ uav_name

    uav_name = LaunchConfiguration('uav_name')

    ld.add_action(DeclareLaunchArgument(
        'uav_name',
        default_value=os.getenv('UAV_NAME', ""),
        description="The uav name used for namespacing.",
    ))

    # #} end of uav_name
    
    ld.add_action(Node(
        package='odin_ros_driver',
        executable='host_sdk_sample',
        name='odin1',
        output='screen',
        namespace=uav_name,
        parameters=[
            {'odom_frame': [uav_name, "/odin_odom"]},
            {'map_frame': [uav_name, "/odin_map"]},
            {'body_frame': [uav_name, "/odin_body"]},
            {'lidar_frame': [uav_name, "/odin_lidar"]},
            {'camera_frame': [uav_name, "/odin_camera"]},
            {'log_dir': "/tmp/odin/log"},
            {'map_dir': "/tmp/odin/map"},
            {'data_dir': "/tmp/odin/data"},
            {'config_dir': "/tmp/odin/config"},
            {'config': config}
        ]
    ))

    # #{ cloud deskewing

    deskew_cloud = LaunchConfiguration('deskew_cloud')

    ld.add_action(DeclareLaunchArgument(
        'deskew_cloud',
        default_value='true',
        description="Run the cloud_raw deskewing node (publishes odin1/cloud_deskewed).",
    ))

    ld.add_action(Node(
        package='odin_ros_driver',
        executable='cloud_deskew_node',
        name='cloud_deskew',
        output='screen',
        namespace=uav_name,
        condition=IfCondition(deskew_cloud),
        parameters=[
            {'cloud_in_topic': "odin1/cloud_raw"},
            {'odom_topic': "odin1/odometry_highfreq"},
            {'cloud_out_topic': "odin1/cloud_deskewed"},
            {'output_mode': "odom"},  # "odom" or "lidar"
            {'time_offset': 0.0},     # [s] correction of the cloud stamp, tune if a fast rotation still smears
            {'max_wait': 0.5},
            {'odom_buffer_duration': 2.0},
            {'max_odom_gap': 0.15},
            {'remove_invalid': True},
        ]
    ))

    # #} end of cloud deskewing

    # ld.add_action(
    #     # Nodes under test
    #     Node(
    #         package='tf2_ros',
    #         namespace='',
    #         executable='static_transform_publisher',
    #         name='odin_camera_tf',
    #         arguments=["0.0", "0.0", "0.0", "-1.57", "0", "-1.57", "odin_body", "odin_camera"],
    #     )
    # )

    # pcd2depth_config_path = os.path.join(this_pkg_path, 'config', 'control_command.yaml')
    # with open(pcd2depth_config_path, 'r') as f:
    #     pcd2depth_params = yaml.safe_load(f) 
    # pcd2depth_calib_path = os.path.join(this_pkg_path, 'config', 'calib.yaml')
    # pcd2depth_params['calib_file_path'] = pcd2depth_calib_path 
    # ld.add_action(Node(
    #     package='odin_ros_driver',
    #     executable='pcd2depth_ros2_node',  
    #     name='pcd2depth_ros2_node',
    #     output='screen',
    #     namespace=namespace,
    #     parameters=[pcd2depth_params]
    # ))

    # # Image overlay node - overlays reprojected points on camera image
    # overlay_config_path = os.path.join(this_pkg_path, 'config', 'control_command.yaml')
    # with open(overlay_config_path, 'r') as f:
    #     overlay_params = yaml.safe_load(f)

    # ld.add_action(Node(
    #     package='odin_ros_driver',
    #     executable='image_overlay_node',  
    #     name='image_overlay_node',
    #     output='screen',
    #     namespace=namespace,
    #     parameters=[overlay_params]
    # ))
    
    return ld
