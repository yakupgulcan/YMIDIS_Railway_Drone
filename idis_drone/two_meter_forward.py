import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, MountControl
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL
import time, math


class ArduLinearY(Node):
    def __init__(self):
        super().__init__('ardupilot_linear_y')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.state = State()
        self.altitude = 0.0
        self.current_pose = PoseStamped()

        # Subscribers
        self.state_sub = self.create_subscription(State, '/mavros/state', self.state_cb, qos)
        self.pose_sub  = self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.pose_cb, qos)

        # Publishers
        self.setpoint_pub = self.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 10)
        self.mount_pub    = self.create_publisher(MountControl, '/mavros/mount_control/command', 10)

        # Services
        self.arming_cli   = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_cli     = self.create_client(SetMode, '/mavros/set_mode')
        self.takeoff_cli  = self.create_client(CommandTOL, '/mavros/cmd/takeoff')

    def state_cb(self, msg: State):
        self.state = msg

    def pose_cb(self, msg: PoseStamped):
        self.altitude = msg.pose.position.z
        self.current_pose = msg

    def wait_for_connection(self, timeout_s=15.0):
        self.get_logger().info('FCU bağlantısı bekleniyor...')
        start = self.get_clock().now()
        while rclpy.ok() and not self.state.connected:
            if (self.get_clock().now() - start) > Duration(seconds=timeout_s):
                self.get_logger().error('FCU bağlantısı zaman aşımına uğradı.')
                return False
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info('FCU bağlı.')
        return True

    def wait_service(self, client, name, timeout_s=10.0):
        if not client.wait_for_service(timeout_sec=timeout_s):
            self.get_logger().error(f'{name} servisi hazır değil!')
            return False
        return True

    def set_mode(self, mode='GUIDED'):
        self.get_logger().info(f'Modu {mode} yapılıyor...')
        if not self.wait_service(self.mode_cli, 'set_mode'): return False
        req = SetMode.Request(custom_mode=mode)
        fut = self.mode_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        ok = fut.result() and fut.result().mode_sent
        self.get_logger().info('Mod ayarlandı.' if ok else 'Mod ayarlanamadı!')
        return ok

    def arm(self, value=True):
        self.get_logger().info('Arm ediliyor...' if value else 'Disarm ediliyor...')
        if not self.wait_service(self.arming_cli, 'arming'): return False
        req = CommandBool.Request(value=value)
        fut = self.arming_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        ok = fut.result() and fut.result().success
        self.get_logger().info('Arm başarılı.' if ok else 'Arm başarısız!')
        return ok

    def takeoff(self, alt=3.0):
        self.get_logger().info(f'Takeoff {alt} m...')
        if not self.wait_service(self.takeoff_cli, 'takeoff'): return False
        req = CommandTOL.Request()
        req.altitude = float(alt)
        req.latitude = 0.0
        req.longitude = 0.0
        req.min_pitch = 0.0
        req.yaw = 0.0
        fut = self.takeoff_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        ok = fut.result() and fut.result().success
        self.get_logger().info('Takeoff komutu gönderildi.' if ok else 'Takeoff komutu başarısız!')
        return ok

    def wait_altitude(self, target_alt=3.0, tol=0.3, timeout_s=30.0):
        self.get_logger().info(f'İrtifa bekleniyor: {target_alt} m ±{tol} m')
        start = time.time()
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.altitude >= (target_alt - tol):
                self.get_logger().info(f'Hedefe ulaşıldı. Anlık z: {self.altitude:.2f} m')
                return True
            if (time.time() - start) > timeout_s:
                self.get_logger().warn(f'Zaman aşımı. Son z: {self.altitude:.2f} m')
                return False

    def goto_position(self, x, y, z, hold_time=1.0):
        target = PoseStamped()
        target.header.frame_id = "map"
        target.pose.position.x = x
        target.pose.position.y = y
        target.pose.position.z = z

        start = time.time()
        while rclpy.ok() and (time.time() - start) < hold_time:
            target.header.stamp = self.get_clock().now().to_msg()
            self.setpoint_pub.publish(target)
            rclpy.spin_once(self, timeout_sec=0.1)

    def move_y_axis(self, distance=10.0, z=3.0, speed=0.3):
        """Move along y-axis with specified speed and distance"""
        self.get_logger().info(f'Y ekseninde hareket başlatılıyor: mesafe={distance} m, hız={speed} m/s, z={z} m')
        hold_time = abs(distance / speed)  # Calculate time needed to travel the distance
        steps = int(hold_time * 10)  # Number of steps for smooth movement (10 Hz update rate)
        step_distance = distance / steps

        for i in range(steps + 1):
            y = step_distance * i
            self.goto_position(y, 0.0, z, hold_time=hold_time/steps)
        self.get_logger().info('Y ekseni hareketi tamamlandı.')

    def set_gimbal_down(self):
        msg = MountControl()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.mode = 2   # MAV_MOUNT_MODE_MAVLINK_TARGETING
        msg.pitch = -90.0
        msg.roll = 0.0
        msg.yaw = 0.0
        self.mount_pub.publish(msg)
        self.get_logger().info("Gimbal aşağıya sabitlendi.")

    def land(self):
        self.get_logger().info('LAND moduna geçiliyor...')
        return self.set_mode('LAND')


def main():
    rclpy.init()
    node = ArduLinearY()
    try:
        if not node.wait_for_connection(): return
        if not node.set_mode('GUIDED'): return
        if not node.arm(True): return
        time.sleep(1.0)

        # 3 m takeoff
        if not node.takeoff(3.0): return
        if not node.wait_altitude(3.0, tol=0.5, timeout_s=30.0): return

        # gimbalı aşağıya sabitle
        node.set_gimbal_down()

        # Y ekseninde hareket (10 m mesafe, 0.3 m/s hız)
        node.move_y_axis(distance=10.0, z=3.0, speed=0.3)

        # iniş
        node.land()

    finally:
        node.get_logger().info('Düğüm kapanıyor.')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
