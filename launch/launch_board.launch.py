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
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

# OTA 共享目录 (宿主挂载 -v /opt/roto_ws:/opt/roto_ws)
OTA_DIR   = "/opt/roto_ws/data/ota"
PARAMS    = os.path.join(OTA_DIR, "params.yaml")

DEFAULT_CART_ID = 'cart-0000001'

# RFID 读写器（UHFReader288 类，厂家 ARM64 libUHFReader.so）：
# RK3588 经 CH340 USB 转 RS232 枚举为 /dev/ttyUSB10。
# 实测（2026-12-20 本机）该读写器固件波特率为 115200（57600 时 OpenComPort=0x30
# 无应答，115200 正常盘存）；厂家编码 115200=6 / 57600=5。
# 若现场某台车确为 57600，设环境变量 RFID_BAUDRATE=57600 即可覆盖，无需改代码。
RFID_BAUDRATE = int(os.environ.get('RFID_BAUDRATE', '115200'))

# RFID 物理通道：auto（默认，TCP 网口优先、不可达时回退 USB 串口）/ tcp / serial。
# 网口参数取自厂家 V1.5 手册 §3.1.5（端口 6000、ComAdr=255），设备 IP 已固化为
# 192.168.2.190。2026-12-21 真机：读写器接 RK eth0 独立直连网段，eth0 由
# NetworkManager 配 192.168.2.200/32 + 192.168.2.190/32 主机路由（never-default）；
# eth1 仍是现场网 192.168.2.2/24，切勿把读写器与 eth1 混为同一二层段。
RFID_TRANSPORT = os.environ.get('RFID_TRANSPORT', 'auto').strip().lower()
RFID_TCP_HOST = os.environ.get('RFID_TCP_HOST', '192.168.2.190').strip()
RFID_TCP_PORT = int(os.environ.get('RFID_TCP_PORT', '6000'))

# 云端设备身份：缺省仍是旧模拟器的 cart-0000001；/etc/roto/mqtt-auth.env 配置
# CLOUD_MQTT_DEVICE_ID=MC-TEST-001 后，整车 cart_id（payload 头部）统一切换。
CART_ID = os.environ.get('CLOUD_MQTT_DEVICE_ID', DEFAULT_CART_ID)
# 云端 topic 统一前缀，正式云端形如 'cart/MC-TEST-001/'（尾部必须带 '/'）；
# 为空时保持历史行为：仅 3 个 OTA topic 带 cart/<id>/ 前缀，其余用 C++ 裸默认。
CLOUD_TOPIC_PREFIX = os.environ.get('CLOUD_MQTT_TOPIC_PREFIX', '')


def _env_bool(name, default):
    val = os.environ.get(name)
    if val is None:
        return default
    return val.strip().lower() in ('1', 'true', 'yes', 'on')


# 无硬件联调时可设 RFID_DRY_RUN=true，节点用固定模拟标签走通 /rfid/session → /cloud/rfid
RFID_DRY_RUN = _env_bool('RFID_DRY_RUN', False)

# 中间帧（is_final=false）省流开关与节流间隔（秒）：
# 弱网/蜂窝现场可设 RFID_PUBLISH_INTERMEDIATE=false，取货窗口内不盘存、只发 1 条 FINAL；
# 或调大 RFID_MIDDLE_FRAME_INTERVAL_SEC（节点默认 1.0s，30s 窗口最多约 30 条中间帧）。
RFID_PUBLISH_INTERMEDIATE = _env_bool('RFID_PUBLISH_INTERMEDIATE', True)
RFID_MIDDLE_FRAME_INTERVAL_SEC = float(
    os.environ.get('RFID_MIDDLE_FRAME_INTERVAL_SEC', '1.0'))

# RFID 结算软门控（阶段二）：true（默认）= ACTION_UNLOCK 动作的乐观中间态
# （UNLOCKED/DOOR_CLOSED/PICKED_UP）不提前置终态，成功数量以 /cloud/rfid FINAL
# 权威裁决为准；读写器静默、FINAL 缺失时由 RFID_FINAL_TIMEOUT_SEC 兜底把动作转
# UNKNOWN 并发 RFID_UNSTABLE 告警，保证任务仍可收尾回 IDLE。
# 现场如需临时回退阶段一"执行器乐观终态"语义，设 RFID_SETTLEMENT_GATE_ENABLED=false。
RFID_SETTLEMENT_GATE_ENABLED = _env_bool('RFID_SETTLEMENT_GATE_ENABLED', True)
RFID_FINAL_TIMEOUT_SEC = float(os.environ.get('RFID_FINAL_TIMEOUT_SEC', '60'))

# PYLON 派能磷酸铁锂 BMS（cart_config.json BMS-01）：RS485 /dev/cart_485_port4，
# 9600 8N1，从站地址 1（2026-12-21 真机实测；旧文档/配置误写为 2，slave=2 时从站
# 无应答，节点持续发 80% 兜底数据，表现为云端恒显 80%），PYLON V1.0.10 HEX-ASCII 帧。
# 物理口映射（2026-12-21 现场确认，12-22 补充）：port0=底盘 / port1=遥控器 /
# port2,3=语音模块1,2 / port4=BMS。CH9344 掉线重枚举后内核名会整体漂移
# （实测 ttyCH9344USB4 -> ttyCH9344USB12，物理通道号=内核名后缀 mod 8 不变），
# cart_485_port4 与语义名 cart_485_bms 由 udev/99-cart.rules 按物理 USB 口 3-1.4 +
# 通道号稳定绑定，与 cart_485_port4 指向同一设备，不随内核编号变化。
# 现场若改了电池波特率/从站地址，设环境变量 BMS_BAUDRATE / BMS_SLAVE_ID 覆盖。
BMS_BAUDRATE = int(os.environ.get('BMS_BAUDRATE', '9600'))
BMS_SLAVE_ID = int(os.environ.get('BMS_SLAVE_ID', '1'))
BMS_LOW_SOC_THRESHOLD_PERCENT = int(os.environ.get('BMS_LOW_SOC_THRESHOLD_PERCENT', '10'))
BMS_LOW_SOC_CLEAR_HYSTERESIS_PERCENT = int(
    os.environ.get('BMS_LOW_SOC_CLEAR_HYSTERESIS_PERCENT', '2'))

# ZL-GPS-012 GPS/北斗定位模块（RS485 Modbus-RTU，9600 8N1 从站 1，寄存器 150..181）。
# 2026-12-28 真机实测：模块响应在 /dev/cart_485_port6（port5 全地址/波特率无应答），
# 故默认用 port6；换线到其它口可设环境变量 GPS_SERIAL_PORT 覆盖，无需改代码。
GPS_SERIAL_PORT = os.environ.get('GPS_SERIAL_PORT', '/dev/cart_485_port6').strip()
GPS_BAUDRATE = int(os.environ.get('GPS_BAUDRATE', '9600'))
GPS_SLAVE_ID = int(os.environ.get('GPS_SLAVE_ID', '1'))

# 数字量 IO 门锁模块（汇控电子 HK-8DO-8DI，RS485 Modbus RTU）：
# 2026-12-28 真机实测：/dev/cart_485_port7，38400 8N1，从站 1。
# 4 路门锁：通道 1~4 = 遥控器 A/B/C/D 门键；channel_modules 为 通道→模块 ID 映射，
# 云端 FORCE_UNLOCK 与订单 ACTION_UNLOCK 按 module_id 查表开锁。
# 云端按钮定义（2026-12-28 确认）：A=饮料柜 B=文创柜 C=冰柜 D=咖啡机柜，
# 故 ch1=饮料柜(FRIDGE-01) ch2=文创柜(MERCH-01) ch3=冰柜(ICE-01) ch4=咖啡机柜(COFFEE-01)。
# 现场调整映射/时长可直接用环境变量覆盖（无需改代码）。
GPIO_SERIAL_PORT = os.environ.get('GPIO_SERIAL_PORT', '/dev/cart_485_port7').strip()
GPIO_BAUDRATE = int(os.environ.get('GPIO_BAUDRATE', '38400'))
GPIO_SLAVE_ID = int(os.environ.get('GPIO_SLAVE_ID', '1'))
GPIO_PULSE_MS = int(os.environ.get('GPIO_PULSE_MS', '1000'))
GPIO_CHANNEL_COUNT = int(os.environ.get('GPIO_CHANNEL_COUNT', '4'))
GPIO_CHANNEL_MODULES = [
    m.strip() for m in os.environ.get(
        'GPIO_CHANNEL_MODULES', 'FRIDGE-01,MERCH-01,ICE-01,COFFEE-01').split(',')
]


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


def generate_launch_description():
    # 如果共享目录里有 params.yaml, 就用它
    ota_params = [PARAMS] if os.path.isfile(PARAMS) else []

    # bridge 配置 - 默认连 Windows Python simulator broker（192.168.0.80:1885，匿名）。
    # 正式云端参数由 /etc/roto/mqtt-auth.env 的 CLOUD_MQTT_* 注入；未配置时与历史版本一致。
    # topic 协议 v1.3: cart/{cart_id}/<裸 topic>；配置 CLOUD_MQTT_TOPIC_PREFIX 后 19 个全量加前缀。
    # 注意: 默认 cloud_username/cloud_password 显式设空 — Windows Python broker
    # 不解析 CONNECT 里的 username/password 字段, 如果 bridge 发了会导致
    # broker 偏移错位解析崩 → subscribe 立刻被断开 (2026-11-29 实测)
    bridge_default = {
        'cloud_broker':   os.environ.get('CLOUD_MQTT_HOST', '192.168.0.80'),
        'cloud_port':     int(os.environ.get('CLOUD_MQTT_PORT', '1885')),
        'cloud_tls':      _env_bool('CLOUD_MQTT_TLS', False),
        'cloud_username': os.environ.get('CLOUD_MQTT_USERNAME', ''),   # 空 = CONNECT flags 不设 username bit
        'cloud_password': os.environ.get('CLOUD_MQTT_PASSWORD', ''),   # 空 = CONNECT flags 不设 password bit
        'device_id':      CART_ID,
        # 空 = C++ 自动用 <device_id>-bridge 作为 client id；也可用 CLOUD_MQTT_CLIENT_ID 显式固定。
        'mqtt_client_id': os.environ.get('CLOUD_MQTT_CLIENT_ID', ''),
        # board 版历史上沿用 C++ 默认 QoS1（sim 版因 Windows broker 兼容性缺省为 0）。
        'cloud_uplink_qos': int(os.environ.get('CLOUD_MQTT_UPLINK_QOS', '1')),
        'cloud_downlink_qos': int(os.environ.get('CLOUD_MQTT_DOWNLINK_QOS', '1')),
        'alarm_publish_interval_ms': 250,
        # state/report 上云节流：本地 Kiosk 仍 1Hz，上云默认 10s；关键状态跳变立即发；0=逐帧。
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
        DeclareLaunchArgument('rfid_enabled', default_value='true',
                              description='是否启动 UHF RFID 读写器驱动 driver_rfid（默认 auto：TCP 192.168.2.190:6000 优先，回退 /dev/ttyUSB10 115200 RS232；可用 RFID_TRANSPORT/RFID_TCP_*/RFID_BAUDRATE 覆盖）'),
        DeclareLaunchArgument('rfid_serial_port', default_value='/dev/ttyUSB10',
                              description='UHF RFID 读写器 RS232 串口（RK3588 当前枚举为 ttyUSB10）'),
        DeclareLaunchArgument('auto_nav_enabled',
                              default_value=os.environ.get('AUTO_NAV_ENABLED', 'false'),
                              description='是否启动 app_auto_nav 自动驾驶编排节点（默认 false 关闭；'
                                          '实车算法联调时设 AUTO_NAV_ENABLED=true 开启）'),
        DeclareLaunchArgument('bms_enabled', default_value='true',
                              description='是否启动 PYLON BMS 驱动 driver_bms（/dev/cart_485_port4 9600 slave=1；'
                                          '串口故障时发固定健康兜底数据 + BMS_LINK_DOWN 告警，不阻塞 state_mgr 自检）'),
        DeclareLaunchArgument('bms_serial_port', default_value='/dev/cart_485_port4',
                              description='PYLON 派能 BMS 的 RS485 串口（udev 按物理 USB 口 3-1.4 + 通道4 生成稳定别名；'
                                          'cart_485_port4 与语义别名 cart_485_bms 等价，不随 ttyCH9344USB 编号漂移）'),
        DeclareLaunchArgument('front_camera_enabled',
                              default_value=os.environ.get('FRONT_CAMERA_ENABLED', 'true'),
                              description='是否启动 Orbbec Gemini335 前深度相机（默认 true；'
                                          '发布 /camera_front/color/image_raw + /camera_front/depth/image_rect_raw + 点云）'),
        # ---- HAL 层（真实硬件，hw 版本）----
        Node(package='driver_gps', executable='driver_gps_hw', name='driver_gps',
             parameters=[{
                 'serial_port': GPS_SERIAL_PORT,
                 'baudrate': GPS_BAUDRATE,
                 'slave_id': GPS_SLAVE_ID,
                 'poll_hz': 1.0,
                 'request_timeout_ms': 1000,
                 'retries': 2,
             }]),
        Node(package='driver_ultrasonic', executable='driver_ultrasonic_hw', name='driver_ultrasonic',
             parameters=[{
                 # 3 通道 485 口（Hub B port8/9/10，udev 稳定别名）
                 'us_front_port': '/dev/cart_485_us_front',   # 前组 A05 一拖四（4 探头扇形朝前）
                 'us_back_port':  '/dev/cart_485_us_back',     # 后组 A05 一拖四（4 探头扇形朝后）
                 'us_side_port':  '/dev/cart_485_us_side',    # E08 转接模组（左/右 A24A）
                 'modbus_timeout_ms': 800,                    # E08 有回波响应 ~200ms；无回波时少等提速
                 'modbus_retries': 0,                        # E08 应答稳定不重试（重试拖慢帧率）
                 'fault_threshold': 3,                        # 连续 3 次失败判 offline
                 'offline_recovery_success': 5,               # 连续 5 次成功恢复 online
                 'topic_prefix': '/sensor/ultrasonic',         # 每路发布 /sensor/ultrasonic/<probe_id>
             }]),
        # IMU：维特 HWT901B-485，RS485 115200 8N1 从站 0x50，Modbus 问答模式
        # 发布 /sensor/imu/data (sensor_msgs/Imu) + /sensor/imu/mag (MagneticField)
        # DTR 方向控制：发请求帧前拉低 DTR(发送方向)，发完拉高 DTR(接收方向)
        Node(package='driver_imu', executable='imu_node', name='driver_imu',
             parameters=[{
                 'serial_port': '/dev/cart_485_imu',   # Hub B port12，udev 语义别名
                 # 方案B：板卡侧已配为 115200（寄存器0x04写0x06），驱动同步；
                 # 100Hz 满足算法团队 EKF 融合输入要求（文档要求 100~200Hz）
                 'baud_rate': 115200,
                 'slave_addr': 0x50,
                 'publish_hz': 100.0,
                 'frame_id': 'imu_link',
                 'cart_id': CART_ID,
             }]),
        # 毫米波雷达：SR71/AFM711，RS485 115200 8N1，COM 主动推送模式（AA AA...55 55）
        # 发布 /sensor/radar/targets (robot_msgs/RadarFrame)
        Node(package='driver_radar', executable='radar_node', name='driver_radar',
             parameters=[{
                 'serial_port': '/dev/cart_485_radar',  # Hub B port11，udev 语义别名
                 'baud_rate': 115200,
                 'radar_frame': 'front_radar',
                 'read_hz': 50.0,
                 'cart_id': CART_ID,
             }]),
        # RTK 定位定向板卡：YXT-982V7，UART1 经 USB-TTL 直连（TTL 电平），115200 8N1
        # 发布 /sensor/rtk/fix (NavSatFix) + /sensor/rtk/geo (GeoLocation) + /sensor/rtk/status (RtkStatus)
        # 数据仅供算法团队（roto-algo 容器）订阅，不上云、不进云端 state/report.location
        Node(package='driver_rtk', executable='rtk_node', name='driver_rtk',
             parameters=[{
                 'serial_port': '/dev/cart_ttl_rtk',   # USB-TTL 直连，udev 语义别名
                 'baud_rate': 115200,
                 'frame_id': 'rtk_link',
                 'publish_hz': 10.0,
                 'configure_on_startup': True,          # 启动下发 LOG COM1 GGA/RMC/HDT ONTIME 1
                 'use_dtr_direction': False,            # USB-TTL 全双工，无需 DTR 方向控制
                 'cart_id': CART_ID,
             }]),
        # Orbbec Gemini 335 前深度相机：USB 2bc5:0800，物理端口 3-1.4.6
        # 发布 /camera_front/color/image_raw + /camera_front/depth/image_rect_raw + 点云
        # 算法团队（roto-algo 容器）订阅 RGB/深度/点云做避障与导航
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('orbbec_camera'),
                             'launch', 'gemini_330_series.launch.py')),
            launch_arguments={
                'camera_name': 'camera_front',        # namespace → /camera_front/*
                'serial_number': '',                 # 单相机留空自动枚举
                'device_num': '1',
                'enable_color': 'true',
                'enable_depth': 'true',
                'enable_point_cloud': 'true',
                'enable_colored_point_cloud': 'false',
                'cloud_frame_id': 'camera_front_link',
                'depth_registration': 'false',       # 深度不与 RGB 对齐（省 CPU，算法侧按需对齐）
                'color_width': '640',
                'color_height': '480',
                'color_fps': '30',
                'depth_width': '640',
                'depth_height': '480',
                'depth_fps': '30',
                'enable_laser': 'true',
                'device_preset': 'Default',
                'log_level': 'warn',
            }.items(),
            condition=IfCondition(LaunchConfiguration('front_camera_enabled')),
        ),
        # 数字量 IO / 门锁：/dev/cart_485_port7 汇控 HK-8DO-8DI（38400 8N1 slave=1）
        # 通道1~4 对应遥控 A/B/C/D 门键；软件脉冲开锁（写1→pulse_ms→写0）
        Node(package='driver_gpio', executable='driver_gpio_hw', name='driver_gpio',
             parameters=[{
                 'serial_port': GPIO_SERIAL_PORT,
                 'baudrate': GPIO_BAUDRATE,
                 'slave_id': GPIO_SLAVE_ID,
                 'channel_count': GPIO_CHANNEL_COUNT,
                 'channel_modules': GPIO_CHANNEL_MODULES,
                 'pulse_ms': GPIO_PULSE_MS,
                 'cart_id': CART_ID,
             }]),
        # 鱼眼左相机：UVC 免驱（VID=05a3 PID=9230），用于左侧避障 + 手势识别
        # 发布 /camera_fisheye_left/image_raw (bgr8) + /image_raw/compressed (jpeg) + /camera_info
        # 算法团队（roto-algo 容器）订阅做两侧避障与招手停车识别
        Node(package='driver_camera', executable='driver_camera_hw',
             name='driver_camera_fisheye_left',
             namespace='camera_fisheye_left',
             parameters=[{
                 'camera_device': '/dev/camera_fisheye_left',  # udev 语义别名（物理端口 3-1.4.4）
                 'width': 1280,
                 'height': 720,
                 'fps': 30,                  # 硬件实测 ~10fps，按能力自适应
                 'frame_id': 'camera_fisheye_left_link',
             }]),
        # 鱼眼右相机：UVC 免驱（VID=05a3 PID=9230），用于右侧避障 + 手势识别
        # 发布 /camera_fisheye_right/image_raw (bgr8) + /image_raw/compressed (jpeg) + /camera_info
        Node(package='driver_camera', executable='driver_camera_hw',
             name='driver_camera_fisheye_right',
             namespace='camera_fisheye_right',
             parameters=[{
                 'camera_device': '/dev/camera_fisheye_right',  # udev 语义别名（物理端口 3-1.4.5）
                 'width': 1280,
                 'height': 720,
                 'fps': 30,
                 'frame_id': 'camera_fisheye_right_link',
             }]),
        Node(package='driver_chassis_rs485', executable='driver_chassis_hw', name='driver_chassis',
             parameters=[{
                 'serial_port': LaunchConfiguration('chassis_serial_port'),
                 'cart_id': CART_ID,
             }]),
        # 2.4G 遥控驱动：读 Q1200 → 映射 → 发布 CmdVel(source=SRC_RC)
        # 架构 v1.2 §6.2：遥控优先级最高，安全联锁（急停/通讯丢失/心跳失速→停车）在节点内完成
        Node(package='driver_remote_24g', executable='driver_remote_hw', name='driver_remote',
             parameters=[{
                 'serial_port': LaunchConfiguration('remote_serial_port'),
                 'output_topic': LaunchConfiguration('remote_output_topic'),
                 'cart_id': CART_ID,
             }]),
        # 语音播报：RS485 BY-E001；dry_run=false，串口打开失败会抛错告警
        Node(package='driver_audio', executable='driver_audio_node', name='driver_audio',
             parameters=[{'dry_run': False}]),
        # UHF RFID：厂家 ARM64 SDK（libUHFReader.so），双通道——
        #   TCP 网口 OpenNetPort（默认 192.168.2.190:6000）/ RS232 OpenComPort（/dev/ttyUSB10 115200）；
        #   transport=auto 时 TCP 优先、失败回退串口（可用 RFID_TRANSPORT/RFID_TCP_HOST/PORT 覆盖）。
        # 解锁后由 app_order_task 发 /rfid/session/start，本节点立即盘存：
        # 空闲轮询维护开门前 baseline → 窗口中间帧 → 多轮确认最终帧 → /cloud/rfid。
        # 通道打开失败节点不退出，后台退避重连（支持网线/USB 热插、读写器晚上电）。
        Node(package='driver_rfid', executable='driver_rfid_node', name='driver_rfid',
             condition=IfCondition(LaunchConfiguration('rfid_enabled')),
             parameters=[{
                 'transport': RFID_TRANSPORT,
                 'tcp_host': RFID_TCP_HOST,
                 'tcp_port': RFID_TCP_PORT,
                 'serial_port': LaunchConfiguration('rfid_serial_port'),
                 'baudrate': RFID_BAUDRATE,
                 'cart_id': CART_ID,
                 'dry_run': RFID_DRY_RUN,
                 'publish_intermediate_frames': RFID_PUBLISH_INTERMEDIATE,
                 'middle_frame_interval_sec': RFID_MIDDLE_FRAME_INTERVAL_SEC,
             }]),
        # PYLON 派能 BMS：RS485 9600 8N1 slave=BMS_SLAVE_ID（默认 1），0x42 定点数遥测 1Hz。
        # 发布 /battery/status（state_mgr 关键驱动心跳 + alarm_warn 阈值 + 云端
        # state/report.battery）与 /alarm（协议原生 bitfield 保护告警，code=BMS_*）。
        # 节点内部 worker 线程跑阻塞事务，独立 1Hz timer 保活发布；串口打不开或
        # 连续 3 次事务失败时改发固定健康兜底数据并报 BMS_LINK_DOWN，不退出。
        Node(package='driver_bms', executable='driver_bms_node', name='driver_bms',
             condition=IfCondition(LaunchConfiguration('bms_enabled')),
             parameters=[{
                 'serial_port': LaunchConfiguration('bms_serial_port'),
                 'baudrate': BMS_BAUDRATE,
                 'slave_id': BMS_SLAVE_ID,
                 'poll_hz': 1.0,
                 'publish_hz': 1.0,
                 'request_timeout_ms': 3000,
                 'retries': 2,
                 'low_soc_threshold_percent': BMS_LOW_SOC_THRESHOLD_PERCENT,
                 'low_soc_clear_hysteresis_percent': BMS_LOW_SOC_CLEAR_HYSTERESIS_PERCENT,
                 'module_id': 'BMS-01',
                 'cart_id': CART_ID,
             }]),

        # ---- Service 层 ----
        # state_mgr：整车状态机 + 指令仲裁（/remote/cmd RC > /motion/command CLOUD
        # 按优先级合并 → /cmd_vel），是底盘唯一运动入口（架构 v1.2 §6.2 / §6.6）
        Node(package='service_state_mgr', executable='state_mgr_node', name='state_mgr',
             parameters=[{'cart_id': CART_ID}]),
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
        # rfid_external_enabled=True：解锁后发 /rfid/session/start 由 driver_rfid 真实盘存，
        # 不再使用节点内置 mock RfidInventory（仿真 launch_board_sim 仍保持默认 false）。
        Node(package='app_order_task', executable='app_order_task_node', name='app_order_task',
             parameters=[{
                 'cart_id': CART_ID,
                 'rfid_external_enabled': True,
                 'gpio_lock_enabled': True,
                 'rfid_settlement_gate_enabled': RFID_SETTLEMENT_GATE_ENABLED,
                 'rfid_final_timeout_sec': RFID_FINAL_TIMEOUT_SEC,
             }]),
        # 真实硬件板：BMS 告警以 driver_bms 解析的协议原生 bitfield 保护位为准
        # （BMS_VOLT_*/BMS_CUR_*/BMS_SYS_*，含 FET/MOS/采样/NTC 等阈值算不出的故障），
        # 关闭 app_alarm_warn 基于 BatteryStatus 数值的 1001~1007 阈值段，避免同一
        # 故障双发。仿真 launch_board_sim 不设此参数，保持默认 true（由 bms_sim 触发）。
        Node(package='app_alarm_warn', executable='app_alarm_warn_node', name='app_alarm_warn',
             parameters=[{'enable_bms_threshold_alarms': False}]),

        # ota_app: 统一节点名为 app_ota_manager (之前 launch 叫 service_ota_app,
        #          手动跑叫 app_ota_manager, 导致验证脚本 grep 不准)
        Node(package='service_ota_app', executable='app_ota_manager_node',
             name='app_ota_manager',
             parameters=ota_params),

        # ---- 自动驾驶编排（L4 App，算法团队与底盘的解耦网关）----
        # 算法团队只与本节点对话：/auto/cmd_vel(提议) + /auto/heartbeat(存活)
        #   + /auto/mode_cmd(ARM/DISARM)；本节点做限幅/500ms看门狗/RC互斥后，
        #   发 /auto/cmd_vel_safe(SRC_CLOUD) → state_mgr 仲裁 → /cmd_vel → 底盘。
        # 默认关闭（auto_nav_enabled=false），实车算法联调时显式开启。
        Node(package='app_auto_nav', executable='app_auto_nav_node',
             name='app_auto_nav',
             condition=IfCondition(LaunchConfiguration('auto_nav_enabled')),
             parameters=[{
                 'cart_id': CART_ID,
                 'heartbeat_timeout_ms': 500,
                 'takeover_timeout_ms': 800,   # 云端远控抢占窗口（/motion/command 800ms 内有帧 → auto 让位）
                 'max_linear_x': 1.0,     # m/s 前向最大（实车可按场景调高）
                 'min_linear_x': -0.5,
                 'max_angular_z': 1.0,
             }]),
    ])
