import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan # We use this to read LiDAR data

class WarehouseMission(Node):
    def __init__(self):
        super().__init__('warehouse_mission')

        # 1. Define Publishers & Subscribers
        # We publish to cmd_vel to move the robot
        self.publisher_ = self.create_publisher(Twist, '/originbot_1/cmd_vel', 10)
        
        # We subscribe to LiDAR and Odometry (Requirement 3)
        self.lidar_subscription = self.create_subscription(LaserScan, '/livox/lidar', self.lidar_callback, 10)
        self.odom_subscription = self.create_subscription(Odometry, '/originbot_1/odom', self.odom_callback, 10)

        # 2. State Machine Variables (Requirement 5)
        self.state = 'IDLE'
        self.obstacle_distance = 10.0 # Default far away
        
        # 3. Control Timer (runs 10 times per second)
        self.timer = self.create_timer(0.1, self.control_loop)
        
        self.get_logger().info("--- Robot System Initialized in IDLE state ---")

    def lidar_callback(self, msg):
        # We take the middle value of the LiDAR scan to see what's directly in front
        # LiDAR arrays can be long; we check the center index
        center_index = len(msg.ranges) // 2
        self.obstacle_distance = msg.ranges[center_index]

    def odom_callback(self, msg):
        # This will be used for goal navigation later
        pass

    def control_loop(self):
        msg = Twist()

        # STATE MACHINE LOGIC
        if self.state == 'IDLE':
            self.get_logger().info("State: IDLE - Starting Mission...")
            self.state = 'NAVIGATING'

        elif self.state == 'NAVIGATING':
            if self.obstacle_distance < 1.0: # If object is closer than 1 meter
                self.state = 'OBSTACLE_DETECTED'
            else:
                msg.linear.x = 0.5 # Move forward
                self.publisher_.publish(msg)

        elif self.state == 'OBSTACLE_DETECTED':
            self.get_logger().warn("State: OBSTACLE_DETECTED! Obstacle at: " + str(round(self.obstacle_distance, 2)))
            msg.linear.x = 0.0 # Stop
            self.publisher_.publish(msg)
            self.state = 'REPLANNING'

        elif self.state == 'REPLANNING':
            self.get_logger().info("State: REPLANNING - Turning left...")
            msg.angular.z = 0.5 # Rotate
            self.publisher_.publish(msg)
            if self.obstacle_distance > 2.0: # If path is clear
                self.state = 'NAVIGATING'

        elif self.state == 'MISSION_COMPLETE':
            msg.linear.x = 0.0
            msg.angular.z = 0.0
            self.publisher_.publish(msg)
            self.get_logger().info("State: MISSION COMPLETE.")

def main(args=None):
    rclpy.init(args=args)
    node = WarehouseMission()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()