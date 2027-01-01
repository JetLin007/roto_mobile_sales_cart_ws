#!/usr/bin/env python3
# =============================================================================
# algo_demo_node.py — 算法团队最小示例节点（算法侧，方案 A）
# -----------------------------------------------------------------------------
# 演示算法与车端的完整契约收发（解耦网关 app_auto_nav 的对端）：
#   订阅（车端→算法）：
#     /chassis/status      (ChassisStatus)  底盘回传，做闭环
#     /sensor/ultrasonic/*  (Range)          超声波避障
#   发布（算法→车端）：
#     /auto/heartbeat      (Bool)           存活信号（>=2Hz）
#     /auto/mode_cmd       (AutoNavMode)     ARM 接管请求
#     /auto/cmd_vel        (CmdVel)          速度提议（限幅由 app_auto_nav 兜底）
#
# 算法团队把感知/定位/规划逻辑填进 plan_step() 即可，收发链路已打通。
#
# 依赖：需要 source 车端 robot_msgs 的 install/setup.bash 才能 import 消息类型。
#       （见 scripts/docker_setup_algo.sh 的挂载方式）
# =============================================================================
import math
import rclpy
from rclpy.node import Node

from std_msgs.msg import Bool
from robot_msgs.msg import ChassisStatus, CmdVel, AutoNavMode
from sensor_msgs.msg import Range


class AlgoDemoNode(Node):
    def __init__(self):
        super().__init__('algo_demo_node')

        # ---- 参数 ----
        self.declare_parameter('arm_on_start', True)   # 启动即请求接管
        self.declare_parameter('target_linear_x', 0.3)  # 示例：恒定前进 0.3 m/s
        self.arm_on_start_ = self.get_parameter('arm_on_start').value
        self.target_vx_ = self.get_parameter('target_linear_x').value

        # ---- 发布 ----
        self.pub_heartbeat_ = self.create_publisher(Bool, '/auto/heartbeat', 10)
        self.pub_mode_ = self.create_publisher(AutoNavMode, '/auto/mode_cmd', 10)
        self.pub_cmd_ = self.create_publisher(CmdVel, '/auto/cmd_vel', 10)

        # ---- 订阅 ----
        self.sub_chassis_ = self.create_subscription(
            ChassisStatus, '/chassis/status', self.chassis_cb, 10)
        # 示例：订阅左/右超声波（算法团队按实际避障需求订阅任意几路）
        self.sub_ul_l_ = self.create_subscription(
            Range, '/sensor/ultrasonic/ul_l', lambda m: self.ultr_cb('L', m), 10)
        self.sub_ul_r_ = self.create_subscription(
            Range, '/sensor/ultrasonic/ul_r', lambda m: self.ultr_cb('R', m), 10)

        # ---- 状态 ----
        self.chassis_speed_ = 0.0
        self.ul_l_range_ = float('inf')
        self.ul_r_range_ = float('inf')
        self.seq_ = 0

        # 启动即请求接管（若 enabled）
        if self.arm_on_start_:
            self.get_logger().info('requesting ARM...')
            self.send_mode(AutoNavMode.CMD_ARM, 'demo_start')

        # 5Hz 心跳 + 20Hz 速度规划
        self.create_timer(0.2, self.heartbeat_tick)
        self.create_timer(0.05, self.plan_step)

    # ---- 底盘回传：做闭环 ----
    def chassis_cb(self, msg):
        self.chassis_speed_ = msg.linear_x
        # 真实算法里这里喂给控制器做反馈（当前速度 vs 目标速度）

    # ---- 超声波：避障示例 ----
    def ultr_cb(self, side, msg):
        if math.isnan(msg.range):
            return
        if side == 'L':
            self.ul_l_range_ = msg.range
        else:
            self.ul_r_range_ = msg.range

    # ---- 心跳：>=2Hz，app_auto_nav 500ms 无心跳会 FAULT 停车 ----
    def heartbeat_tick(self):
        b = Bool()
        b.data = True
        self.pub_heartbeat_.publish(b)

    def send_mode(self, cmd, reason):
        m = AutoNavMode()
        m.header.timestamp_ms = self.now_ms()
        m.header.protocol_version = '1.3'
        m.command = cmd
        m.reason = reason
        self.pub_mode_.publish(m)

    # ---- 规划步：算法核心。这里只做"前进+避障"的示例 ----
    def plan_step(self):
        # 避障逻辑：左/右任一 <0.5m 则原地旋转让开
        vx = self.target_vx_
        wz = 0.0
        if self.ul_l_range_ < 0.5 or self.ul_r_range_ < 0.5:
            vx = 0.0
            wz = 0.5 if self.ul_l_range_ < self.ul_r_range_ else -0.5

        # 封帧：注意带 expire_at_ms（app_auto_nav 据此判过期）
        c = CmdVel()
        c.header.timestamp_ms = self.now_ms()
        c.header.protocol_version = '1.3'
        c.header.msg_id = f'algo-{self.seq_}'
        c.linear_x = vx
        c.angular_z = wz
        c.enable = True
        c.expire_at_ms = self.now_ms() + 500   # 500ms 有效，配合 20Hz 发布
        c.seq = self.seq_                      # 会话内递增，驱动侧据此丢弃非递增帧
        self.seq_ += 1
        self.pub_cmd_.publish(c)

    def now_ms(self):
        return self.get_clock().now().nanoseconds // 1_000_000


def main():
    rclpy.init()
    node = AlgoDemoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
