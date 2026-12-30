# =============================================================================
# launch_algo.launch.py — 算法侧启动文件（算法团队维护，与车端 launch 解耦）
# -----------------------------------------------------------------------------
# 车端 launch_board.launch.py 一行都不用改；算法节点全部在这里起。
# 算法团队后续把感知/定位/规划节点加进来即可。
# =============================================================================
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # 最小示例：算法节点（算法团队替换为自己的感知/规划/控制节点）
        Node(
            package='algo_demo',          # 算法团队按自己包名改
            executable='algo_demo_node',
            name='algo_demo_node',
            output='screen',
            parameters=[{
                'arm_on_start': True,
                'target_linear_x': 0.3,
            }],
        ),
    ])
