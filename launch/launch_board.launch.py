"""板端真实硬件启动文件（RK3576S）。

不含 sim 工具；HAL 层使用 *_hw 可执行文件连接真实硬件。
容器内通过 `ros2 launch /opt/roto_ws/launch/launch_board.launch.py` 启动。

OTA 重启兼容:
  - params.yaml 从宿主共享目录 /opt/roto_ws/data/ota/params.yaml 读取
  - 容器重启后 bridge + ota_app 自动带正确参数起来
  - ota_app 启动瞬间 report_last_result() → 上报 OTA 最终状态
"""
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument

# OTA 共享目录 (宿主挂载 -v /opt/roto_ws:/opt/roto_ws)
OTA_DIR   = "/opt/roto_ws/data/ota"
PARAMS    = os.path.join(OTA_DIR, "params.yaml")


def generate_launch_description():
    # 如果共享目录里有 params.yaml, 就用它
    ota_params = [PARAMS] if os.path.isfile(PARAMS) else []

    # bridge 配置 - 连 Windows Python simulator broker
    # topic 协议 v1.3: cart/{cart_id}/ota/xxx
    # 注意: cloud_username/cloud_password 显式设空 — Windows Python broker
    # 不解析 CONNECT 里的 username/password 字段, 如果 bridge 发了会导致
    # broker 偏移错位解析崩 → subscribe 立刻被断开 (2026-11-29 实测)
    bridge_default = {
        'cloud_broker':  '192.168.0.80',
        'cloud_port':    1885,
        'cloud_tls':     False,
        'cloud_username': '',   # 空 = CONNECT flags 不设 username bit
        'cloud_password': '',   # 空 = CONNECT flags 不设 password bit
        'device_id':     'cart-0000001',
        # OTA MQTT topic (与 Windows simulator 协议对齐)
        'ota_app_topic':     'cart/cart-0000001/ota/app/version',
        'ota_chassis_topic': 'cart/cart-0000001/ota/chassis/version',
        'ota_status_topic':  'cart/cart-0000001/ota/status',
    }

    # 本地 Kiosk broker（宿主 mosquitto 1883）鉴权参数。
    # 账号口令不写入 git 仓库：docker run 通过 --env-file /etc/roto/mqtt-auth.env
    # 注入 LOCAL_MQTT_USERNAME / LOCAL_MQTT_PASSWORD；缺省为空 = 匿名（兼容旧 broker）。
    local_bridge_default = {
        'mqtt_username': os.environ.get('LOCAL_MQTT_USERNAME', ''),
        'mqtt_password': os.environ.get('LOCAL_MQTT_PASSWORD', ''),
    }

    return LaunchDescription([
        DeclareLaunchArgument('chassis_serial_port', default_value='/dev/cart_485_port0',
                              description='底盘 STM32 所在的 RS485 串口（udev 别名 cart_485_port0~15）'),
        DeclareLaunchArgument('remote_serial_port', default_value='/dev/cart_485_port1',
                              description='Q1200 2.4G 遥控器 RS485 串口（udev 稳定别名，经 STM32 透传；'
                                          'cart_485_port0=底盘，port1=遥控器）'),
        DeclareLaunchArgument('remote_output_topic', default_value='/remote/cmd',
                              description='遥控指令输出话题：默认 /remote/cmd 由 state_mgr 指令仲裁消费，'
                                          '仲裁后统一输出 /cmd_vel 给底盘。勿设为 /cmd_vel——会与 state_mgr '
                                          '形成双发布者冲突。仅在单独跑 driver_remote 做协议联调（不启动 state_mgr）'
                                          '时才用 /cmd_vel 直通。'),
        # ---- HAL 层（真实硬件，hw 版本）----
        Node(package='driver_gps', executable='driver_gps_hw', name='driver_gps'),
        Node(package='driver_ultrasonic', executable='driver_ultrasonic_hw', name='driver_ultrasonic'),
        Node(package='driver_gpio', executable='driver_gpio_hw', name='driver_gpio'),
        Node(package='driver_camera', executable='driver_camera_hw', name='driver_camera'),
        Node(package='driver_chassis_rs485', executable='driver_chassis_hw', name='driver_chassis',
             parameters=[{
                 'serial_port': LaunchConfiguration('chassis_serial_port'),
                 'cart_id': 'cart-0000001',
             }]),
        # 2.4G 遥控驱动：读 Q1200 → 映射 → 发布 CmdVel(source=SRC_RC)
        # 架构 v1.2 §6.2：遥控优先级最高，安全联锁（急停/通讯丢失/心跳失速→停车）在节点内完成
        Node(package='driver_remote_24g', executable='driver_remote_hw', name='driver_remote',
             parameters=[{
                 'serial_port': LaunchConfiguration('remote_serial_port'),
                 'output_topic': LaunchConfiguration('remote_output_topic'),
                 'cart_id': 'cart-0000001',
             }]),
        # 语音播报：RS485 BY-E001；dry_run=false，串口打开失败会抛错告警
        Node(package='driver_audio', executable='driver_audio_node', name='driver_audio',
             parameters=[{'dry_run': False}]),

        # ---- Service 层 ----
        # state_mgr：整车状态机 + 指令仲裁（/remote/cmd RC > /motion/command CLOUD
        # 按优先级合并 → /cmd_vel），是底盘唯一运动入口（架构 v1.2 §6.2 / §6.6）
        Node(package='service_state_mgr', executable='state_mgr_node', name='state_mgr',
             parameters=[{'cart_id': 'cart-0000001'}]),
        Node(package='service_cloud_comm', executable='comm_mqtt_cloud',
             name='service_cloud_comm',
             parameters=[bridge_default]),
        Node(package='service_local_comm', executable='comm_mqtt_private', name='service_local_comm',
             parameters=[local_bridge_default]),
        # config：订阅 /config/update 做配置热更新；缺它云端下发的 config/update 会被丢弃
        # 注意：该节点只声明了 config_base_dir / target_nodes，未声明 cart_id，不要传 cart_id
        # target_nodes：APPLIED 后推送 payload 字符串到这些节点；业务参数按 key 映射独立推送
        Node(package='service_config', executable='service_config_node', name='service_config',
             parameters=[{'target_nodes': ['/state_mgr', '/app_order_task']}]),

        # ---- App 层 ----
        Node(package='app_order_task', executable='app_order_task_node', name='app_order_task'),
        Node(package='app_alarm_warn', executable='app_alarm_warn_node', name='app_alarm_warn'),

        # ota_app: 统一节点名为 app_ota_manager (之前 launch 叫 service_ota_app,
        #          手动跑叫 app_ota_manager, 导致验证脚本 grep 不准)
        Node(package='service_ota_app', executable='app_ota_manager_node',
             name='app_ota_manager',
             parameters=ota_params),
    ])
