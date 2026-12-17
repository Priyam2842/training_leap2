#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

class EKF_Monitor(Node):
    
    def __init__(self):
        
        super().__init__("ekf_op_node")
        self.get_logger().info("EKF op node has started")
        self.get_logger().info('Listening to /odometry/filtered...')
        self.sub = self.create_subscription(Odometry, "/odometry/filtered", self.Odom_Publisher_callback_function, 10)
    
    def Odom_Publisher_callback_function(self, msg: Odometry):

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # Velocities (m/s and rad/s)
        vx = msg.twist.twist.linear.x
        vyaw = msg.twist.twist.angular.z

        self.get_logger().info(
            f'Pos: x={x:+.3f} m, y={y:+.3f} m | '
            f'Vel: vx={vx:+.3f} m/s, vyaw={vyaw:+.3f} rad/s',
            throttle_duration_sec=1.0
            
        )


def main(args=None):
    
    rclpy.init(args=args)
    node = EKF_Monitor()
    rclpy.spin(node)
    rclpy.shutdown()
    
if __name__ == "__main__":
    main()


'''
x, y, yaw_deg tell you where the rover is relative to where it spawned, while vx, 
vyaw tell you how fast it is currently driving and turning.



'''