#!/usr/bin/env python3
"""
Q1 夹爪控制脚本，支持键盘控制。

通过 /aima/hal/hand/command 话题发送 HandCommandArray 指令，
同时订阅 /aima/hal/hand/state 显示实时状态。

每只手 2 个关节:
  - wrist_yaw_joint : 腕部偏航 (position=0, stiffness=20, damping=1)
  - finger_joint    : 手指开合 (velocity=500, effort=1000, stiffness=0, damping=0)
    打开: position=1.0, 闭合: position=0.0

手腕偏航 (wrist_yaw) 键盘控制：
  g/G     - 左手腕左转 (position -= 0.1)
  h/H     - 左手腕右转 (position += 0.1)
  j/J     - 右手腕左转 (position -= 0.1)
  k/K     - 右手腕右转 (position += 0.1)
  u/U     - 双手腕回零 (position = 0.0)

键盘控制（手指）：
  o/O     - 双手张开 (finger position=1.0)
  p/P     - 双手闭合 (finger position=0.0)
  1       - 仅左手张开
  2       - 仅左手闭合
  3       - 仅右手张开
  4       - 仅右手闭合
  i/I     - 打印当前状态
  Ctrl+C  - 退出

用法：
  source /opt/ros/humble/setup.bash
  source ./msgs/install/share/aimdk_msgs/local_setup.bash 
  python3 tools/hand_control.py

  # 自定义频率
  python3 tools/hand_control.py --rate 50
"""

import argparse
import sys
import threading
import time

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
except ImportError:
    print("错误: rclpy 不可用。请先加载 ROS2 环境：")
    print("  source /opt/ros/humble/setup.bash")
    sys.exit(1)

try:
    from aimdk_msgs.msg import HandCommandArray, HandCommand, HandStateArray
    from aimdk_msgs.srv import SetRobotRuntimeModel
except ImportError:
    print("错误: aimdk_msgs 不可用。请先编译并加载：")
    print("  cd <mc_framework_q1_c 根目录>")
    print("  ./build.sh")
    print("  source ./msgs/install/share/aimdk_msgs/local_setup.bash ")
    sys.exit(1)

SERVICE_NAME = "/aimdk_5Fmsgs/srv/SetRobotRuntimeModel"
SERVICE_TIMEOUT_SEC = 5.0

# 手指关节：按实机标定（与 SDK 一致）
POS_OPEN = 1.53
POS_CLOSE = 0.0


def _make_wrist_cmd(side, position=0.0):
    """创建腕部偏航关节指令"""
    hc = HandCommand()
    hc.name = f'{side}_wrist_yaw_joint'
    hc.position = position
    hc.velocity = 0.0
    hc.effort = 0.0
    hc.stiffness = 20.0
    hc.damping = 1.0
    return hc


def _make_finger_cmd(side, position):
    """创建手指关节指令"""
    hc = HandCommand()
    hc.name = f'{side}_finger_joint'
    hc.position = position
    hc.velocity = 500.0
    hc.effort = 500.0
    hc.stiffness = 0.0
    hc.damping = 0.0
    return hc


class HandControlNode(Node):
    def __init__(self, cmd_topic, state_topic, rate_hz):
        super().__init__('hand_control_node')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # ── 发布器 ──
        self.publisher = self.create_publisher(HandCommandArray, cmd_topic, qos)

        # ── 订阅器 ──
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        self.subscriber = self.create_subscription(
            HandStateArray, state_topic, self._on_state, sensor_qos)

        # ── 当前指令缓存 ──
        self.cmd = HandCommandArray()
        self.cmd.left_hand_type.value = 1
        self.cmd.right_hand_type.value = 1

        # 手腕偏航位置状态（从 state 初始化）
        self.left_wrist_pos = None
        self.right_wrist_pos = None

        # 初始状态: 双手闭合
        self._rebuild_cmd(left_pos=POS_CLOSE, right_pos=POS_CLOSE)

        self.rate_hz = rate_hz
        self.period_sec = 1.0 / rate_hz
        self.lock = threading.Lock()
        self.last_state = None

        self.get_logger().info(
            f'夹爪控制节点已启动: cmd={cmd_topic}, state={state_topic}, rate={rate_hz}Hz')

        # 调用 SetRobotRuntimeModel 服务释放夹爪控制权
        self._release_hand_control()

    def _release_hand_control(self):
        """调用服务设置 enable_hand_ctrl: false，释放夹爪控制权"""
        client = self.create_client(SetRobotRuntimeModel, SERVICE_NAME)
        if not client.wait_for_service(timeout_sec=SERVICE_TIMEOUT_SEC):
            self.get_logger().error(f'服务 {SERVICE_NAME} 不可用，跳过夹爪控制权释放')
            return

        request = SetRobotRuntimeModel.Request()
        request.runtime_model.waist_status = True
        request.runtime_model.enable_hand_ctrl = False
        request.runtime_model.left_hand_status.value = 0
        request.runtime_model.right_hand_status.value = 0

        self.get_logger().info('调用 SetRobotRuntimeModel 释放夹爪控制权...')
        future = client.call_async(request)
        future.add_done_callback(self._release_hand_control_callback)

    def _release_hand_control_callback(self, future):
        try:
            response = future.result()
            if response.response.state.value == 1:  # SUCCESS
                self.get_logger().info('夹爪控制权释放成功')
            else:
                self.get_logger().error(f'释放夹爪控制权失败: {response}')
        except Exception as e:
            self.get_logger().error(f'服务调用失败: {e}')

    def _rebuild_cmd(self, left_pos, right_pos):
        """重建左右手指令列表"""
        self.cmd.left_hands = [
            _make_wrist_cmd('left', self.left_wrist_pos),
            _make_finger_cmd('left', left_pos),
        ]
        self.cmd.right_hands = [
            _make_wrist_cmd('right', self.right_wrist_pos),
            _make_finger_cmd('right', right_pos),
        ]

    # ── 控制方法 ──

    def set_left(self, pos):
        with self.lock:
            self.cmd.left_hands = [
                _make_wrist_cmd('left', self.left_wrist_pos),
                _make_finger_cmd('left', pos),
            ]
        self.get_logger().info(f'左手 finger → position={pos:.1f}\r\n')

    def set_right(self, pos):
        with self.lock:
            self.cmd.right_hands = [
                _make_wrist_cmd('right', self.right_wrist_pos),
                _make_finger_cmd('right', pos),
            ]
        self.get_logger().info(f'右手 finger → position={pos:.1f}\r\n')

    def set_both(self, pos):
        with self.lock:
            self._rebuild_cmd(left_pos=pos, right_pos=pos)
        self.get_logger().info(f'双手 finger → position={pos:.1f}\r\n')

    # ── 手腕偏航控制方法 ──

    def wrist_left(self, delta):
        """左手腕偏航调整"""
        with self.lock:
            self.left_wrist_pos += delta
            # 直接更新左手腕关节指令（不影响手指）
            if self.cmd.left_hands:
                self.cmd.left_hands[0].position = self.left_wrist_pos
        self.get_logger().info(f'左手腕 yaw → position={self.left_wrist_pos:.2f}\r\n')

    def wrist_right(self, delta):
        """右手腕偏航调整"""
        with self.lock:
            self.right_wrist_pos += delta
            # 直接更新右手腕关节指令（不影响手指）
            if self.cmd.right_hands:
                self.cmd.right_hands[0].position = self.right_wrist_pos
        self.get_logger().info(f'右手腕 yaw → position={self.right_wrist_pos:.2f}\r\n')

    def wrist_both_zero(self):
        """双手腕偏航回零"""
        with self.lock:
            self.left_wrist_pos = 0.0
            self.right_wrist_pos = 0.0
            # 直接更新手腕关节指令（不影响手指）
            if self.cmd.left_hands:
                self.cmd.left_hands[0].position = 0.0
            if self.cmd.right_hands:
                self.cmd.right_hands[0].position = 0.0
        self.get_logger().info('双手腕 yaw → 回零\r\n')

    # ── 状态回调 ──

    def _on_state(self, msg):
        self.last_state = msg

    def print_state(self):
        if self.last_state is None:
            self.get_logger().warn('尚未收到手部状态数据')
            return

        print("\n" + "═" * 70)
        print("  手部实时状态")
        print("═" * 70)

        for label, hand_type, hands in [
            ('左手', self.last_state.left_hand_type, self.last_state.left_hands),
            ('右手', self.last_state.right_hand_type, self.last_state.right_hands),
        ]:
            print(f"\n  {label} (type={hand_type.value})")
            if hands:
                print(f"  {'关节名':<28s} {'位置':>8s} {'速度':>8s} {'力矩':>8s} {'线圈温':>6s} {'电机温':>6s}")
                print("  " + "─" * 66)
                for hs in hands:
                    print(f"  {hs.name:<28s} {hs.position:>8.3f} {hs.velocity:>8.3f} "
                          f"{hs.effort:>8.3f} {hs.coil_temp:>6d} {hs.motor_temp:>6d}")

        print("═" * 70 + "\n")

    # ── 主循环 ──

    def run(self):
        self.print_controls()

        keyboard_thread = threading.Thread(target=self.keyboard_listener, daemon=True)
        keyboard_thread.start()

        next_time = time.monotonic()
        count = 0

        while rclpy.ok():
            next_time += self.period_sec

            with self.lock:
                self.cmd.header.sequence = count
                self.cmd.header.stamp = self.get_clock().now().to_msg()
                self.publisher.publish(self.cmd)

            count += 1
            if count == 1:
                self.get_logger().info('首次发布 - DDS 连接已建立\r\n')
            elif count % (int(self.rate_hz) * 10) == 0:
                self.get_logger().info(f'已发布 {count} 条消息 ({count / self.rate_hz:.1f}s)\r\n')

            sleep_time = next_time - time.monotonic()
            if sleep_time > 0:
                time.sleep(sleep_time)
            else:
                next_time = time.monotonic()

    def print_controls(self):
        print("\n" + "=" * 55)
        print("  Q1 夹爪控制 - 键盘指令")
        print("=" * 55)
        print("  【手指控制】")
        print("    o/O  - 双手张开    (position=1.0)")
        print("    p/P  - 双手闭合    (position=0.0)")
        print("    1    - 仅左手张开")
        print("    2    - 仅左手闭合")
        print("    3    - 仅右手张开")
        print("    4    - 仅右手闭合")
        print("  【手腕偏航控制】")
        print("    g/G  - 左手腕左转  (yaw -= 0.1)")
        print("    h/H  - 左手腕右转  (yaw += 0.1)")
        print("    j/J  - 右手腕左转  (yaw -= 0.1)")
        print("    k/K  - 右手腕右转  (yaw += 0.1)")
        print("    u/U  - 双手腕回零")
        print("  【其他】")
        print("    i/I  - 打印当前状态")
        print("    Ctrl+C - 退出")
        print("=" * 55)
        print("\n按键控制（无回显）：\n")

    def keyboard_listener(self):
        try:
            import termios
            import tty

            fd = sys.stdin.fileno()
            old_settings = termios.tcgetattr(fd)
            try:
                tty.setraw(fd)

                while rclpy.ok():
                    try:
                        ch = sys.stdin.read(1)

                        if ch == '\x03':  # Ctrl+C
                            break
                        elif ch in ('o', 'O'):
                            self.set_both(1.0)
                        elif ch in ('p', 'P'):
                            self.set_both(0.0)
                        elif ch == '1':
                            self.set_left(1.0)
                        elif ch == '2':
                            self.set_left(0.0)
                        elif ch == '3':
                            self.set_right(1.0)
                        elif ch == '4':
                            self.set_right(0.0)
                        elif ch in ('g', 'G'):
                            self.wrist_left(-0.1)
                        elif ch in ('h', 'H'):
                            self.wrist_left(0.1)
                        elif ch in ('j', 'J'):
                            self.wrist_right(-0.1)
                        elif ch in ('k', 'K'):
                            self.wrist_right(0.1)
                        elif ch in ('u', 'U'):
                            self.wrist_both_zero()
                        elif ch in ('i', 'I'):
                            self.print_state()

                    except Exception:
                        break

            finally:
                termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

        except ImportError:
            print("注意: 非 raw 模式。每次输入后按回车。")
            while rclpy.ok():
                try:
                    line = input("> ").strip().lower()
                    if line == 'o':
                        self.set_both(1.0)
                    elif line == 'p':
                        self.set_both(0.0)
                    elif line == '1':
                        self.set_left(1.0)
                    elif line == '2':
                        self.set_left(0.0)
                    elif line == '3':
                        self.set_right(1.0)
                    elif line == '4':
                        self.set_right(0.0)
                    elif line == 'g':
                        self.wrist_left(-0.1)
                    elif line == 'h':
                        self.wrist_left(0.1)
                    elif line == 'j':
                        self.wrist_right(-0.1)
                    elif line == 'k':
                        self.wrist_right(0.1)
                    elif line == 'u':
                        self.wrist_both_zero()
                    elif line == 'i':
                        self.print_state()
                except EOFError:
                    break


def main():
    parser = argparse.ArgumentParser(description='Q1 夹爪控制脚本')
    parser.add_argument(
        '--cmd-topic', type=str,
        default='/aima/hal/hand/command',
        help='手部指令话题名 (默认: /aima/hal/hand/command)')
    parser.add_argument(
        '--state-topic', type=str,
        default='/aima/hal/hand/state',
        help='手部状态话题名 (默认: /aima/hal/hand/state)')
    parser.add_argument(
        '--rate', type=float, default=50.0,
        help='发布频率 Hz (默认: 50.0)')
    args = parser.parse_args()

    rclpy.init()

    try:
        node = HandControlNode(args.cmd_topic, args.state_topic, args.rate)
        node.run()
    except KeyboardInterrupt:
        print('\n正在停止夹爪控制节点...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
