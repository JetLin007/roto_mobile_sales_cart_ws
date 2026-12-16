"""本机仿真启动文件（WSL2 / amd64 开发机）。

包含 sim_chassis / sim_tablet 仿真工具，用于无硬件时的联调。
板端镜像不使用此文件，板端请用 launch/launch_board.launch.py。

sim 包位于 tools/sim/，本机构建需显式包含：
    colcon build --paths src/* tools/sim/sim_chassis tools/sim/sim_tablet
"""
from launch import LaunchDescription
from launch_ros.actions import Node

# sim 默认连本机 broker（与 PC 端 Python 模拟器同机联调时用 127.0.0.1:1883）。
# 联调真实云端时通过 ros2 launch 参数 override：
#   ros2 launch ... service_cloud_comm cloud_broker:=<ip> cloud_port:=1883 cloud_tls:=true
SIM_CART_ID = 'cart-0000001'
bridge_default = {
    'cloud_broker':  '127.0.0.1',
    'cloud_port':    1883,
    'cloud_tls':     False,
    'cloud_username': '',   # 空 = CONNECT 不设 username bit（Python broker 兼容）
    'cloud_password': '',
    'device_id':     SIM_CART_ID,
    'ota_app_topic':     f'cart/{SIM_CART_ID}/ota/app/version',
    'ota_chassis_topic': f'cart/{SIM_CART_ID}/ota/chassis/version',
    'ota_status_topic':  f'cart/{SIM_CART_ID}/ota/status',
}

def generate_launch_description():
    return LaunchDescription([
        # HAL layer (stub)
        Node(package='driver_gps', executable='driver_gps_stub', name='driver_gps'),
        Node(package='driver_ultrasonic', executable='driver_ultrasonic_stub', name='driver_ultrasonic'),
        Node(package='driver_gpio', executable='driver_gpio_stub', name='driver_gpio'),
        Node(package='driver_camera', executable='driver_camera_stub', name='driver_camera'),

        # Sim tools
        Node(package='sim_chassis', executable='sim_chassis', name='sim_chassis'),
        Node(package='sim_tablet', executable='sim_tablet', name='sim_tablet'),

        # ---- Service layer ----
        # state_mgr：整车状态机 + 指令仲裁（/remote/cmd RC > /motion/command CLOUD → /cmd_vel），
        # 同时是 /state/get|set 服务端；app_order_task 接单依赖它，缺它会导致所有订单被拒
        Node(package='service_state_mgr', executable='state_mgr_node', name='state_mgr',
             parameters=[{'cart_id': SIM_CART_ID}]),
        # config：订阅 /config/update 做配置热更新；缺它云端下发的 config/update 会被丢弃
        # 注意：该节点只声明了 config_base_dir / target_nodes，未声明 cart_id，
        #       不要传 cart_id（未声明参数会导致节点构造时抛异常退出）
        Node(package='service_config', executable='service_config_node', name='service_config'),
        Node(package='service_cloud_comm', executable='comm_mqtt_cloud',
             name='service_cloud_comm',
             parameters=[bridge_default]),

        # ---- App layer ----
        Node(package='app_order_task', executable='app_order_task_node', name='app_order_task'),
        Node(package='app_alarm_warn', executable='app_alarm_warn_node', name='app_alarm_warn'),
        Node(package='service_ota_app', executable='app_ota_manager_node', name='service_ota_app'),
    ])