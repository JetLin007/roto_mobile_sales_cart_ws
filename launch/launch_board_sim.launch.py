"""板端模拟启动文件（RK3576S / RK3588，不接任何外设）。

用途：把 RK 平台寄给云端后台团队联调时，无真实硬件情况下跑通整车 ROS 链路，
     让 state_mgr 自检通过进入 IDLE，从而验证全部云端通信（订单/远控/设备/
     配置/OTA/对时/状态/库存/告警）。HAL 层全部使用 *_stub 发假数据；
     BMS 由独立的 driver_bms_sim 节点模拟（发 /battery/status）。

与 launch_board.launch.py 的差异：
  - HAL: *_hw → *_stub（gps/ultrasonic/gpio/camera/chassis），不打开任何串口
  - 不启动 driver_remote_24g（无 2.4G 遥控器；云端联调不需要）
  - 新增 driver_bms_sim（发逼真电池假数据）
  - 其余 Service / App 节点与 broker 配置与 board 版完全一致
生产环境（接真实硬件）请用 launch_board.launch.py。
"""
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument

# OTA 共享目录（与 board 版一致，宿主挂载对齐）
OTA_DIR = "/opt/roto_ws/data/ota"
PARAMS = os.path.join(OTA_DIR, "params.yaml")

SIM_CART_ID = 'cart-0000001'

# 云端设备身份：缺省仍是旧模拟器的 cart-0000001；/etc/roto/mqtt-auth.env 配置
# CLOUD_MQTT_DEVICE_ID=MC-TEST-001 后，整车 cart_id（payload 头部）统一切换。
CART_ID = os.environ.get('CLOUD_MQTT_DEVICE_ID', SIM_CART_ID)
# 云端 topic 统一前缀，正式云端形如 'cart/MC-TEST-001/'（尾部必须带 '/'）；
# 为空时保持历史行为：仅 3 个 OTA topic 带 cart/<id>/ 前缀，其余用 C++ 裸默认。
CLOUD_TOPIC_PREFIX = os.environ.get('CLOUD_MQTT_TOPIC_PREFIX', '')


def _env_bool(name, default):
    val = os.environ.get(name)
    if val is None:
        return default
    return val.strip().lower() in ('1', 'true', 'yes', 'on')


# 19 个云端 topic 裸名，必须与 mqtt_cloud_bridge.cpp 的 declare_parameter 默认值一一对应。
# 配置 CLOUD_MQTT_TOPIC_PREFIX 后全部加前缀，落在设备账号被授权的 cart/<device_id>/# 命名空间。
_CLOUD_TOPICS_BARE = {
    'ota_app_topic':        'ota/app/version',
    'ota_chassis_topic':    'ota/chassis/version',
    'ota_status_topic':     'ota/status',
    'order_topic':          'cmd/order',
    'cancel_topic':         'cmd/cancel',
    'query_topic':          'cmd/query',
    'motion_topic':         'cmd/motion',
    'device_topic':         'cmd/device',
    'voice_topic':          'cmd/voice',
    'config_topic':         'config/update',
    'time_sync_resp_topic': 'cmd/time_sync_resp',
    'ack_topic':            'cmd/ack',
    'task_event_topic':     'task/event',
    'state_report_topic':   'state/report',
    'rfid_topic':           'rfid/inventory',
    'alarm_notify_topic':   'alarm/notify',
    'time_sync_req_topic':  'cmd/time_sync_req',
    'voice_config_topic':   'cmd/voice_config',
    'voice_library_topic':  'voice/library',
}

# bridge 配置：全部可由 CLOUD_MQTT_* 环境变量覆盖（docker run --env-file /etc/roto/mqtt-auth.env）。
# 缺省值逐字保持旧 Windows Python simulator broker 行为（192.168.0.80:1885、匿名、上行 QoS0），
# 即不配置任何 CLOUD_MQTT_* 变量时与历史版本完全一致。
bridge_default = {
    'cloud_broker':   os.environ.get('CLOUD_MQTT_HOST', '192.168.0.80'),
    'cloud_port':     int(os.environ.get('CLOUD_MQTT_PORT', '1885')),
    'cloud_tls':      _env_bool('CLOUD_MQTT_TLS', False),
    'cloud_username': os.environ.get('CLOUD_MQTT_USERNAME', ''),   # 空 = CONNECT 不设 username bit（Python broker 兼容）
    'cloud_password': os.environ.get('CLOUD_MQTT_PASSWORD', ''),
    'device_id':      CART_ID,
    # 空 = C++ 自动用 <device_id>-bridge 作为 client id；也可用 CLOUD_MQTT_CLIENT_ID 显式固定，
    # 避免与云端后端使用相同 client_id 互相踢线。
    'mqtt_client_id': os.environ.get('CLOUD_MQTT_CLIENT_ID', ''),
    # 根因（探针验证）：Windows 模拟器 broker 对单连接短时间内连发多条 PUBLISH 会
    # 主动断开连接（连发≥2 条告警即被踢，间隔≥200ms 逐条发则稳定）。bridge 突发 7 条
    # 告警时每 2s 被踢一轮，下行 OFF 命令落在断连窗口丢失 → CLEARED 不上报、ACTIVE 持续。
    # 修复：mqtt_cloud_bridge 对 alarm/notify 做队列化限速，逐条间隔发出。
    # 缺省上行 QoS0 保留（减少 PUBACK 交互，叠加更稳）；正式云端用 env 覆盖为 1。
    'cloud_uplink_qos': int(os.environ.get('CLOUD_MQTT_UPLINK_QOS', '0')),
    'cloud_downlink_qos': int(os.environ.get('CLOUD_MQTT_DOWNLINK_QOS', '1')),
    'alarm_publish_interval_ms': 250,
    # state/report 上云节流：state_mgr 本地仍 1Hz 刷新 Kiosk，但上云默认 10s 一条，
    # 关键状态（system_state/急停/故障码）跳变立即发；0=逐帧转发。
    'cloud_state_min_interval_ms': int(os.environ.get('CLOUD_STATE_MIN_INTERVAL_MS', '10000')),
    # MQTT keepalive 秒；broker 约 1.5× 后发 LWT OFFLINE（15→约22.5s，满足30s掉线发现）。
    'mqtt_keep_alive_seconds': int(os.environ.get('MQTT_KEEP_ALIVE_SECONDS', '15')),
}

if CLOUD_TOPIC_PREFIX:
    # 正式云端：19 个 topic 统一加 cart/<device_id>/ 前缀（含 LWT 状态遗嘱，自动落在授权命名空间）。
    for _param, _bare in _CLOUD_TOPICS_BARE.items():
        bridge_default[_param] = CLOUD_TOPIC_PREFIX + _bare
else:
    # 旧 Windows 模拟器：仅 3 个 OTA topic 带前缀，其余 topic 参数不传、走 C++ 裸默认。
    bridge_default.update({
        'ota_app_topic':     f'cart/{CART_ID}/ota/app/version',
        'ota_chassis_topic': f'cart/{CART_ID}/ota/chassis/version',
        'ota_status_topic':  f'cart/{CART_ID}/ota/status',
    })

# 本地 Kiosk broker（宿主 mosquitto 1883）鉴权参数。
# 账号口令不写入 git 仓库：docker run 通过 --env-file /etc/roto/mqtt-auth.env
# 注入 LOCAL_MQTT_USERNAME / LOCAL_MQTT_PASSWORD；缺省为空 = 匿名（兼容旧 broker）。
local_bridge_default = {
    'mqtt_username': os.environ.get('LOCAL_MQTT_USERNAME', ''),
    'mqtt_password': os.environ.get('LOCAL_MQTT_PASSWORD', ''),
}


def generate_launch_description():
    ota_params = [PARAMS] if os.path.isfile(PARAMS) else []

    return LaunchDescription([
        DeclareLaunchArgument('chassis_serial_port', default_value='/dev/cart_485_port0',
                              description='（模拟模式忽略）底盘串口，仅保留参数兼容'),
        DeclareLaunchArgument('sim_bms_fault', default_value='false',
                              description='true=driver_bms_sim 轮换模拟 6 种 BMS 保护故障（低压/过压/过放/过流/短路/过温），供验证 alarm/notify 链路；默认 false 保持健康电池数据'),
        DeclareLaunchArgument('sim_order_fail_all', default_value='false',
                              description='true=order_task 模拟整订单所有动作必定 FAILED，供验证 task/event 的 FAILED 终态与全失败收尾；默认 false'),
        DeclareLaunchArgument('sim_order_fail_prob', default_value='0.0',
                              description='[0.0-1.0] 每个订单动作独立概率 FAILED，模拟偶发外设故障联调；默认 0.0 不随机失败'),
        
        # ---- HAL 层（stub：无真实硬件，发假数据）----
        Node(package='driver_gps', executable='driver_gps_stub', name='driver_gps'),
        Node(package='driver_ultrasonic', executable='driver_ultrasonic_stub', name='driver_ultrasonic'),
        Node(package='driver_gpio', executable='driver_gpio_stub', name='driver_gpio',
             parameters=[{
                 'channel_count': 4,
                 'channel_modules': ['MERCH-01', 'FRIDGE-01', 'ICE-01', 'COFFEE-01'],
                 'pulse_ms': 1000,
                 'cart_id': CART_ID,
             }]),
        Node(package='driver_camera', executable='driver_camera_stub', name='driver_camera'),
        # 底盘 stub：不打开串口，20ms 控制环发 /chassis/status|mode|io_status，
        # 反馈 comm_ok=true / fault_code=0 / estop=false → state_mgr 判定 chassis 在线
        Node(package='driver_chassis_rs485', executable='driver_chassis_stub', name='driver_chassis',
             parameters=[{'cart_id': CART_ID}]),
        # BMS 模拟：发 /battery/status（SOC~80% / 48V / 25℃）→ state_mgr 自检通过 +
        # state/report 的 battery 有逼真数据；刻意保持健康不触发低电误报。
        # sim_bms_fault:=true 时轮换模拟 6 种 BMS 保护故障，供验证 alarm/notify 链路。
        Node(package='driver_bms_sim', executable='driver_bms_sim', name='driver_bms',
             parameters=[{'sim_bms_fault_enabled': LaunchConfiguration('sim_bms_fault')}]),
        # 语音播报：sim 模式无 RS485 硬件，dry_run=true 只打日志验证查库/拼装逻辑
        Node(package='driver_audio', executable='driver_audio_node', name='driver_audio',
             parameters=[{'dry_run': True}]),

        # ---- Service 层 ----
        # state_mgr：整车状态机 + 指令仲裁 + /state/get|set 服务端
        # 模拟联调：放宽心跳阈值到 5000ms（避免 DDS 偶发抖动误判 FAULT），
        # 并开启 fault_auto_recover（心跳恢复后自动 FAULT→IDLE，不卡死联调）；
        # react_to_critical_alarm=false：联调期 CRITICAL 告警（如 BMS 保护）只上行
        #   alarm/notify 不触发整车 FAULT 降级，避免 system_state 跳动干扰观察；
        #   要验证"告警→FAULT 降级"联动时改回 true（生产 launch_board 默认 true，安全）。
        # 生产 launch_board 不传这些参数，保持默认 1500ms + 不自动恢复 + 告警降级。
        Node(package='service_state_mgr', executable='state_mgr_node', name='state_mgr',
             parameters=[{'cart_id': CART_ID,
                          'heartbeat_timeout_ms': 5000,
                          'fault_auto_recover': True,
                          'fault_auto_recover_grace_ms': 3000,
                          'react_to_critical_alarm': False}]),
        Node(package='service_cloud_comm', executable='comm_mqtt_cloud',
             name='service_cloud_comm',
             parameters=[bridge_default]),
        Node(package='service_local_comm', executable='comm_mqtt_private', name='service_local_comm',
             parameters=[local_bridge_default]),
        # config：订阅 /config/update 做配置热更新
        # target_nodes：APPLIED 后推送 payload 字符串到这些节点；业务参数（心跳/SKU 白名单）按 key 映射独立推送
        Node(package='service_config', executable='service_config_node', name='service_config',
             parameters=[{'target_nodes': ['/state_mgr', '/app_order_task']}]),
        # time_sync：主动上行 cmd/time_sync_req + 消费 cmd/time_sync_resp 计算时钟 offset
        Node(package='service_time_sync', executable='time_sync_node', name='time_sync',
             parameters=[{'cart_id': CART_ID}]),

        # ---- App 层 ----
        Node(package='app_order_task', executable='app_order_task_node', name='app_order_task',
             parameters=[{'cart_id': CART_ID,
                          'gpio_lock_enabled': True,
                          'sim_fail_all_actions': LaunchConfiguration('sim_order_fail_all'),
                          'sim_fail_random_prob': LaunchConfiguration('sim_order_fail_prob')}]),
        Node(package='app_alarm_warn', executable='app_alarm_warn_node', name='app_alarm_warn',
             parameters=[{'sim_bms_republish_interval_ms': 10000}]),
        # 联调专用：接收 cmd/device 的 SIM_ALARM_ON(5)/OFF(6) 远程开/关模拟异常告警
        Node(package='app_alarm_warn', executable='sim_alarm_control_node', name='sim_alarm_control'),

        # ota_app: 统一节点名 app_ota_manager
        Node(package='service_ota_app', executable='app_ota_manager_node',
             name='app_ota_manager',
             parameters=ota_params),
    ])
