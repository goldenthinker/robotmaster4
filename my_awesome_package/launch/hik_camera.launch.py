from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # 声明启动参数
    camera_ip_arg = DeclareLaunchArgument(
        'camera_ip',
        default_value='',
        description='IP address of the Hikvision camera'
    )
    
    camera_serial_arg = DeclareLaunchArgument(
        'camera_serial', 
        default_value='',
        description='Serial number of the Hikvision camera'
    )
    
    camera_name_arg = DeclareLaunchArgument(
        'camera_name',
        default_value='hik_camera',
        description='Name of the camera'
    )
    
    exposure_time_arg = DeclareLaunchArgument(
        'exposure_time',
        default_value='10000.0',
        description='Exposure time in microseconds'
    )
    
    gain_arg = DeclareLaunchArgument(
        'gain',
        default_value='0.0',
        description='Gain value'
    )
    
    frame_rate_arg = DeclareLaunchArgument(
        'frame_rate', 
        default_value='30.0',
        description='Frame rate in Hz'
    )
    
    pixel_format_arg = DeclareLaunchArgument(
        'pixel_format',
        default_value='Mono8',
        description='Pixel format (Mono8, RGB8, BGR8)'
    )
    
    auto_reconnect_arg = DeclareLaunchArgument(
        'auto_reconnect',
        default_value='true',
        description='Enable auto-reconnection'
    )
    
    # 创建节点
    hik_camera_node = Node(
        package='hik_camera',
        executable='hik_camera_node',
        name='hik_camera_node',
        output='screen',
        parameters=[{
            'camera_ip': LaunchConfiguration('camera_ip'),
            'camera_serial': LaunchConfiguration('camera_serial'),
            'camera_name': LaunchConfiguration('camera_name'),
            'exposure_time': LaunchConfiguration('exposure_time'),
            'gain': LaunchConfiguration('gain'),
            'frame_rate': LaunchConfiguration('frame_rate'),
            'pixel_format': LaunchConfiguration('pixel_format'),
            'auto_reconnect': LaunchConfiguration('auto_reconnect'),
            'camera_info_url': '',
        }],
        remappings=[
            ('image_raw', 'camera/image_raw'),
            ('camera_info', 'camera/camera_info')
        ]
    )
    
    return LaunchDescription([
        camera_ip_arg,
        camera_serial_arg,
        camera_name_arg,
        exposure_time_arg,
        gain_arg,
        frame_rate_arg,
        pixel_format_arg,
        auto_reconnect_arg,
        hik_camera_node,
    ])
