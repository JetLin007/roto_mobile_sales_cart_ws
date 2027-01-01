# =============================================================================
# launch_algo.launch.py — 算法侧启动文件（算法团队维护，与车端 launch 解耦）
# -----------------------------------------------------------------------------
# 车端 launch_board.launch.py 一行都不用改；算法节点全部在这里起。
# algo_demo_node.py 是独立 Python 脚本（非 ament 包，无 setup.py/package.xml），
# 因此用 ExecuteProcess 直接拉起；后续算法做成标准 ROS2 包后，可换成
# Node(package='xxx', executable='xxx')。
# =============================================================================
import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess


def generate_launch_description():
    # demo 脚本与本 launch 文件同目录（容器内固定为 /opt/algo_ws）
    demo_script = os.path.join(
        os.path.dirname(os.path.abspath(__file__)), 'algo_demo_node.py')

    return LaunchDescription([
        ExecuteProcess(
            cmd=[
                'python3', demo_script,
                '--ros-args',
                '-p', 'arm_on_start:=true',
                '-p', 'target_linear_x:=0.3',
            ],
            output='screen',
        ),
    ])
