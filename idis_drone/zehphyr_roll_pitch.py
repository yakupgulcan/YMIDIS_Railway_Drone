#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.duration import Duration
from rclpy.time import Time
import mavros_msgs
from geometry_msgs.msg import PoseStamped, Quaternion
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode, CommandHome, CommandLong
from std_srvs.srv import Trigger
from sensor_msgs.msg import Imu
import math
import time

class PlaneController(Node):
    def __init__(self):
        super().__init__('plane_controller')
        
        # QoS for reliable communication
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # Subscribers
        self.state_sub = self.create_subscription(
            State,
            '/mavros/state',
            self.state_cb,
            qos_profile
        )
        self.imu_sub = self.create_subscription(
            Imu,
            '/mavros/imu/data',
            self.imu_cb,
            qos_profile
        )
        
        # Publishers
        self.local_pos_pub = self.create_publisher(
            PoseStamped,
            '/mavros/setpoint_position/local',
            10
        )
        self.attitude_target_pub = self.create_publisher(
            mavros_msgs.msg.AttitudeTarget,  # Note: Use the correct msg type if needed
            '/mavros/setpoint_attitude/target',
            10
        )
        
        # Services
        self.arming_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.takeoff_client = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.land_client = self.create_client(CommandTOL, '/mavros/cmd/land')
        
        # Variables
        self.current_state = State()
        self.current_heading = 0.0
        self.current_altitude = 0.0
        self.rate = self.create_rate(20)  # 20 Hz
        
        # Wait for clients
        self.get_logger().info('Waiting for service clients...')
        while not self.arming_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Arming service not available...')
        while not self.set_mode_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Set mode service not available...')
        while not self.takeoff_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Takeoff service not available...')
        while not self.land_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Land service not available...')
        self.get_logger().info('All services ready!')
        
        # Specific angles (in radians): roll=10deg, pitch=5deg, yaw=0deg
        # Convert to radians
        self.target_roll = math.radians(10.0)
        self.target_pitch = math.radians(5.0)
        self.target_yaw = 0.0
        
    def state_cb(self, msg):
        self.current_state = msg
        
    def imu_cb(self, msg):
        # Extract yaw from quaternion (simple approximation)
        q = msg.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        self.current_heading = math.atan2(siny_cosp, cosy_cosp)
        
        # For altitude, in SITL, you might need global position or local, but for simplicity, assume from state or add altimeter sub
        # Here, we'll use a placeholder; in real, subscribe to /mavros/global_position/rel_alt
        self.current_altitude = msg.linear_acceleration.z  # Placeholder, replace with actual alt sub
    
    def arm(self):
        req = CommandBool.Request()
        req.value = True
        future = self.arming_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            if future.result().success:
                self.get_logger().info('Vehicle armed')
            else:
                self.get_logger().error('Arming failed')
        else:
            self.get_logger().error('Arming service call failed')
    
    def set_flight_mode(self, flight_mode):
        req = SetMode.Request()
        req.custom_mode = flight_mode
        future = self.set_mode_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            if future.result().mode_sent:
                self.get_logger().info(f'Flight mode set to {flight_mode}')
            else:
                self.get_logger().error(f'Failed to set flight mode to {flight_mode}')
        else:
            self.get_logger().error('Set mode service call failed')
    
    def takeoff(self, altitude=10.0):
        req = CommandTOL.Request()
        req.altitude = altitude
        future = self.takeoff_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            if future.result().success:
                self.get_logger().info(f'Takeoff initiated to {altitude}m')
            else:
                self.get_logger().error('Takeoff failed')
        else:
            self.get_logger().error('Takeoff service call failed')
    
    def land(self):
        req = CommandTOL.Request()
        req.altitude = 0.0  # Immediate land
        future = self.land_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            if future.result().success:
                self.get_logger().info('Landing initiated')
            else:
                self.get_logger().error('Landing failed')
        else:
            self.get_logger().error('Land service call failed')
    
    def set_attitude(self, roll, pitch, yaw, thrust=0.5):
        # Create AttitudeTarget message
        att_msg = mavros_msgs.msg.AttitudeTarget()
        att_msg.type_mask = mavros_msgs.msg.AttitudeTarget.IGNORE_THRUST  # Ignore thrust for attitude only
        att_msg.body_roll = roll
        att_msg.body_pitch = pitch
        att_msg.body_yaw = yaw
        att_msg.thrust = thrust  # Set thrust factor
        
        # Convert to quaternion if needed, but AttitudeTarget uses Euler-like body rates/angles
        # For fixed angles, use type_mask to ignore angular rates if holding attitude
        att_msg.type_mask |= mavros_msgs.msg.AttitudeTarget.IGNORE_BODY_RATE_X | \
                              mavros_msgs.msg.AttitudeTarget.IGNORE_BODY_RATE_Y | \
                              mavros_msgs.msg.AttitudeTarget.IGNORE_BODY_RATE_Z
        
        self.attitude_target_pub.publish(att_msg)
    
    def wait_for_altitude(self, target_alt, tolerance=1.0, timeout=60.0):
        start_time = self.get_clock().now()
        while (self.get_clock().now() - start_time).nanoseconds / 1e9 < timeout:
            if abs(self.current_altitude - target_alt) < tolerance:
                self.get_logger().info(f'Reached target altitude {target_alt}m')
                return True
            self.rate.sleep()
        self.get_logger().warn('Timeout waiting for altitude')
        return False
    
    def run_sequence(self):
        # Step 1: Set to GUIDED mode (for ArduPlane)
        self.set_flight_mode('GUIDED')
        
        # Step 2: Arm
        self.arm()
        time.sleep(2)  # Wait for arming
        
        # Step 3: Takeoff
        self.takeoff(altitude=10.0)
        
        # Wait for takeoff
        if not self.wait_for_altitude(10.0):
            self.get_logger().error('Takeoff failed, aborting')
            return
        
        # Step 4: Set attitude for specified time (e.g., 10 seconds)
        self.get_logger().info('Setting attitude: roll=10deg, pitch=5deg, yaw=0deg')
        start_time = time.time()
        duration = 10.0  # Hold for 10 seconds
        while (time.time() - start_time) < duration:
            self.set_attitude(self.target_roll, self.target_pitch, self.target_yaw, thrust=0.6)
            self.rate.sleep()
        
        # Step 5: Land
        self.land()
        
        # Wait for landing
        self.wait_for_altitude(0.0, tolerance=0.5, timeout=60.0)
        self.get_logger().info('Mission complete!')
    
    def destroy_node(self):
        self.get_logger().info('Shutting down node')
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = PlaneController()
    
    try:
        node.run_sequence()
    except KeyboardInterrupt:
        pass
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()