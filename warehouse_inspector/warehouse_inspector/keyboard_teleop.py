"""
keyboard_teleop.py — 键盘遥控节点 (按住移动, 松开停止)

两种输入模式 (input_mode 参数: auto=自动 / evdev / stdin):
  1) evdev 模式 — 本地物理键盘, 精确"按住/松开":
     直接读 /dev/input/eventX 的按下/松开事件, 按住→动, 松开→立即停
  2) stdin 模式 — SSH 远程控制 (推荐远程, 默认自动选择):
     读取当前终端 stdin (与 teleop_twist_keyboard 同原理, SSH 下可用):
     按住键 → 终端键盘重复产生字符流 → 持续移动
     松开   → 字符流停止 → auto_stop_timeout(默认 0.25s) 后自动发零
     效果 ≈ 按住动、松开停 (松开后最多延迟 0.25s)
   auto: 检测到本地键盘设备用 evdev, 否则用 stdin (SSH 场景)

按键映射:
  W 前进    S 后退    A 左移    D 右移
  Q 左转    E 右转
  Space 急停 (清空按键, 立即零速度)
  + / -    速度倍率 ±20%

依赖: python3-evdev (仅 evdev 模式), stdin 模式仅标准库

用法:
  ros2 run warehouse_inspector keyboard_teleop                              # 自动
  ros2 run warehouse_inspector keyboard_teleop --ros-args -p input_mode:=stdin
  ros2 run warehouse_inspector keyboard_teleop --ros-args \
      -p input_mode:=evdev -p device:=/dev/input/eventX                 # 指定物理键盘

权限注意: /dev/input/eventX 需要 input 组 —— sudo usermod -aG input mikl 后重新登录
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

import glob
import os
import select
import sys
import termios
import threading
import time
import tty

try:
    import evdev
    from evdev import ecodes
    HAVE_EVDEV = True
except ImportError:
    HAVE_EVDEV = False

KEY_MAP = {
    ecodes.KEY_W: 'w', ecodes.KEY_S: 's', ecodes.KEY_A: 'a', ecodes.KEY_D: 'd',
    ecodes.KEY_Q: 'q', ecodes.KEY_E: 'e',
    ecodes.KEY_SPACE: 'space',
    ecodes.KEY_EQUAL: 'plus', ecodes.KEY_KPPLUS: 'plus',
    ecodes.KEY_MINUS: 'minus', ecodes.KEY_KPMINUS: 'minus',
} if HAVE_EVDEV else {}

CHAR_MAP = {
    'w': 'w', 'W': 'w',
    's': 's', 'S': 's',
    'a': 'a', 'A': 'a',
    'd': 'd', 'D': 'd',
    'q': 'q', 'Q': 'q',
    'e': 'e', 'E': 'e',
    ' ': 'space',
    '+': 'plus', '=': 'plus',
    '-': 'minus', '_': 'minus',
}

class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('keyboard_teleop')

        self.declare_parameter('linear_vel', 0.3)
        self.declare_parameter('linear_y_vel', 0.3)
        self.declare_parameter('angular_vel', 0.8)
        self.declare_parameter('speed_step', 0.1)
        self.declare_parameter('device', '')
        self.declare_parameter('input_mode', 'auto')
        self.declare_parameter('keepalive_hz', 10.0)
        self.declare_parameter('auto_stop_timeout', 0.25)

        self.linear_x_vel = self.get_parameter('linear_vel').value
        self.linear_y_vel = self.get_parameter('linear_y_vel').value
        self.angular_z_vel = self.get_parameter('angular_vel').value
        self.speed_step = self.get_parameter('speed_step').value
        keepalive_hz = self.get_parameter('keepalive_hz').value
        self.auto_stop_timeout = self.get_parameter('auto_stop_timeout').value

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.keys = set()
        self.lock = threading.Lock()
        self.running = True
        self.input_is_stdin = False
        self.last_input = 0.0

        mode = self.get_parameter('input_mode').value
        if mode == 'stdin':
            self.input_is_stdin = True
        elif mode == 'evdev':
            if not HAVE_EVDEV:
                self.get_logger().error('未安装 python3-evdev, 回退 stdin 模式')
                self.input_is_stdin = True
            else:
                self.input_is_stdin = False
        else:
            if HAVE_EVDEV and self.find_device() is not None:
                self.input_is_stdin = False
            else:
                self.input_is_stdin = True

        if keepalive_hz > 0.0:
            self.create_timer(1.0 / keepalive_hz, self.timer_cb)

        if self.input_is_stdin:
            self.thread = threading.Thread(target=self.stdin_loop, daemon=True)
            self.get_logger().info(
                '输入模式: stdin (SSH 远程) — 按住 WASD 移动, 松开自动停')
        else:
            self.thread = threading.Thread(target=self.evdev_loop, daemon=True)
            self.get_logger().info('输入模式: evdev (本地物理键盘) — 按住移动, 松开即停')
        self.thread.start()

        self.get_logger().info(
            f'键盘遥控就绪: fwd={self.linear_x_vel:.2f} strf={self.linear_y_vel:.2f} m/s, '
            f'rot={self.angular_z_vel:.2f} rad/s')
        self.get_logger().info(
            'W/S 前后  Q/E 横移  A/D 旋转  Space 急停\n'
            '调速: 按住移动键再按 +/- 调对应轴 (如 A+ 调旋转速度), 单独 +/- 全调')

    def find_device(self):
        dev_path = self.get_parameter('device').value
        if dev_path:
            return evdev.InputDevice(dev_path)

        for path in sorted(glob.glob('/dev/input/by-id/*-event-kbd')):
            try:
                dev = evdev.InputDevice(path)
                keys = dev.capabilities(verbose=False).get(ecodes.EV_KEY, [])
                if ecodes.KEY_W in keys and ecodes.KEY_A in keys:
                    self.get_logger().info(f'使用键盘: {dev.name} ({path})')
                    return dev
            except Exception:
                continue

        for path in evdev.list_devices():
            try:
                dev = evdev.InputDevice(path)
                keys = dev.capabilities(verbose=False).get(ecodes.EV_KEY, [])
                if ecodes.KEY_W in keys and ecodes.KEY_A in keys:
                    self.get_logger().info(f'使用键盘: {dev.name} ({path})')
                    return dev
            except Exception:
                continue
        return None

    def evdev_loop(self):

        while self.running:
            dev = self.find_device()
            if dev is None:
                self.get_logger().warn(
                    '未找到键盘设备, 3s 后重试 (可先用 device 参数指定, 如 /dev/input/event3)')
                if self._sleep_interruptible(3.0):
                    return
                continue
            self.dev = dev
            try:
                for event in dev.read_loop():
                    if event.type != ecodes.EV_KEY:
                        continue
                    key = KEY_MAP.get(event.code)
                    if key is None:
                        continue
                    if event.value == 1:
                        with self.lock:
                            self.keys.add(key)
                        if key == 'plus':
                            self.adjust_axis_speed(+1.0)
                        elif key == 'minus':
                            self.adjust_axis_speed(-1.0)
                        elif key == 'space':
                            with self.lock:
                                self.keys.clear()
                        self.publish_twist()
                    elif event.value == 0:
                        with self.lock:
                            self.keys.discard(key)
                        self.publish_twist()

            except (OSError, evdev.DeviceError) as e:
                self.get_logger().error(f'键盘读取失败: {e} (设备可能被拔出/断连)')
            finally:

                with self.lock:
                    self.keys.clear()
                self.publish_twist()
            if not self.running:
                return
            self._sleep_interruptible(1.0)

    def _sleep_interruptible(self, seconds: float) -> bool:
        """分片睡眠, 返回 True=节点要退出了"""
        deadline = time.time() + seconds
        while self.running and time.time() < deadline:
            time.sleep(min(0.2, max(0.0, deadline - time.time())))
        return not self.running

    def stdin_loop(self):
        """SSH 终端字符流: 按住→重复字符→续命; 松开→超时→停"""
        fd = sys.stdin.fileno()
        try:
            old = termios.tcgetattr(fd)
        except termios.error:
            self.get_logger().error(
                'stdin 不是终端设备! 键盘节点必须用 ros2 run 在终端中直接启动\n'
                '        (不能通过 ros2 launch 启动 — 与 teleop_twist_keyboard 相同的限制,\n'
                '         因为 launch 子进程的 stdin 不是终端)')
            return
        try:
            tty.setcbreak(fd)
            self.get_logger().info('在 SSH 终端中按住 WASD 控制, 松开自动停 (Ctrl+C 退出)')
            while self.running:
                r, _, _ = select.select([fd], [], [], 0.05)
                if not r:
                    continue
                try:
                    data = os.read(fd, 64)
                except OSError:
                    break
                if not data:
                    break
                for ch in data.decode('utf-8', 'ignore'):
                    self.handle_char(ch)
        finally:

            try:
                termios.tcsetattr(fd, termios.TCSADRAIN, old)
            except termios.error:
                pass

    def handle_char(self, ch):
        key = CHAR_MAP.get(ch)
        if key is None:
            return
        with self.lock:
            self.keys.add(key)
            self.last_input = time.time()
        if key == 'plus':
            self.adjust_axis_speed(+1.0)
        elif key == 'minus':
            self.adjust_axis_speed(-1.0)
        elif key == 'space':
            with self.lock:
                self.keys.clear()
        self.publish_twist()

    def compute_twist(self):
        with self.lock:
            k = set(self.keys)
        t = Twist()

        if 'w' in k:
            t.linear.x += self.linear_x_vel
        if 's' in k:
            t.linear.x -= self.linear_x_vel
        if 'q' in k:
            t.linear.y += self.linear_y_vel
        if 'e' in k:
            t.linear.y -= self.linear_y_vel
        if 'a' in k:
            t.angular.z += self.angular_z_vel
        if 'd' in k:
            t.angular.z -= self.angular_z_vel
        return t

    def publish_twist(self):
        """按键事件驱动: 即时发布 (松开即停的关键)"""
        self.pub.publish(self.compute_twist())

    def timer_cb(self):
        """保活重发 + stdin 模式"松开超时停" (auto_stop_timeout 无输入 → 清空按键)"""
        if self.input_is_stdin:
            with self.lock:
                if self.keys and (time.time() - self.last_input > self.auto_stop_timeout):
                    self.keys.clear()
        self.publish_twist()

    def adjust_speed(self, direction):

        with self.lock:
            held = set(self.keys)
        if 'w' in held or 's' in held:
            self.linear_x_vel = max(0.05, min(2.0, self.linear_x_vel + direction * self.speed_step))
            self.get_logger().info(f'前进速度: {self.linear_x_vel:.2f} m/s')
        elif 'q' in held or 'e' in held:
            self.linear_y_vel = max(0.05, min(2.0, self.linear_y_vel + direction * self.speed_step))
            self.get_logger().info(f'横移速度: {self.linear_y_vel:.2f} m/s')
        elif 'a' in held or 'd' in held:
            self.angular_z_vel = max(0.1, min(5.0, self.angular_z_vel + direction * self.speed_step))
            self.get_logger().info(f'旋转速度: {self.angular_z_vel:.2f} rad/s')
        else:
            self.linear_x_vel = max(0.05, min(2.0, self.linear_x_vel + direction * self.speed_step))
            self.linear_y_vel = max(0.05, min(2.0, self.linear_y_vel + direction * self.speed_step))
            self.angular_z_vel = max(0.1, min(5.0, self.angular_z_vel + direction * self.speed_step))
            self.get_logger().info(
                f'全调: fwd={self.linear_x_vel:.2f} strf={self.linear_y_vel:.2f} '
                f'rot={self.angular_z_vel:.2f}')

    def destroy_node(self):
        self.running = False

        try:
            zero = Twist()
            self.pub.publish(zero)
        except Exception:
            pass
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
