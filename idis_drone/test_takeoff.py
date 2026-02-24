import rclpy
from rclpy.node import Node
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL
from mavros_msgs.msg import State
import time

class TakeoffTest(Node):
    def __init__(self):
        super().__init__('takeoff_test_node')
        self.state = State()
        self.state_sub = self.create_subscription(State, '/mavros/state', self.state_cb, 10)
        
        self.mode_cli = self.create_client(SetMode, '/mavros/set_mode')
        self.arm_cli = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.takeoff_cli = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        
    def state_cb(self, msg):
        self.state = msg

    def run_takeoff(self):
        print("Waiting for FCU connection...")
        while rclpy.ok() and not self.state.connected:
            rclpy.spin_once(self, timeout_sec=0.1)

        print("Setting GUIDED mode...")
        req = SetMode.Request(custom_mode='GUIDED')
        fut = self.mode_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        
        print("Arming...")
        req = CommandBool.Request(value=True)
        fut = self.arm_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut)

        time.sleep(1)

        print("Taking off to 10m...")
        req = CommandTOL.Request()
        req.altitude = 10.0
        req.latitude = 0.0
        req.longitude = 0.0
        req.min_pitch = 0.0
        req.yaw = 0.0
        fut = self.takeoff_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        
        print("Takeoff result:", fut.result().success if fut.result() else "Failed")

def main():
    rclpy.init()
    node = TakeoffTest()
    node.run_takeoff()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
