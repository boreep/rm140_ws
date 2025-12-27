from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 1. 定义公共参数字典
    # 这些是左手和右手都通用的配置
    common_params = {
        'gripper_sub_topic': 'gripper_cmd',
        'rate_hz': 20.0,
        # --- 力控参数 ---
        'force_limit': 300.0,       # 力阈值
        'integration_gain': 1.5,    # 积分增益
        'recovery_gain': 0.2,       # 回握增益
        'input_tolerance': 4096     # 输入死区
    }

    return LaunchDescription([
        # 启动左手控制节点
        Node(
            package='hand_control_cpp',
            executable='gripper_hand_controller',
            namespace='left_arm',
            output='screen',
            parameters=[{
                **common_params,        # 展开公共参数
            }]
        ),
        
        # 启动右手控制节点
        Node(
            package='hand_control_cpp',
            executable='gripper_hand_controller',
            namespace='right_arm',
            output='screen',
            parameters=[{
                **common_params,         # 展开公共参数
            }]
        )
    ])