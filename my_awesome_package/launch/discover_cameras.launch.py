from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import FindExecutable

def generate_launch_description():
    # 创建一个临时节点来发现相机设备
    discover_cameras_node = Node(
        package='hik_camera',
        executable='hik_camera_node',
        name='discover_cameras',
        output='screen',
        parameters=[{
            'camera_ip': '',
            'camera_serial': '',
            'auto_reconnect': False,
        }],
        # 这个节点会立即退出并列出可用设备
        on_exit=[
            ExecuteProcess(
                cmd=['echo', 'Camera discovery completed. Check the log above for available devices.'],
                output='screen'
            )
        ]
    )
    
    return LaunchDescription([
        discover_cameras_node,
    ])
