import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np
import math

class JointStateNode(Node):
    def __init__(self):
        super().__init__('joint_state_node')
        self.publisher_ = self.create_publisher(JointState, 'joint_states', 10)
        self.timer_ = self.create_timer(0.0005, self.control_loop)
        self.l1 = 0.5
        self.l2 = 0.4
        self.current_theta = np.array([math.radians(0.010), math.radians(0.010)])
        self.t = 0
        self.dt = 0.001
    def control_loop(self):
        theta1, theta2 = self.current_theta[0], self.current_theta[1]
        J = np.array([
            [-self.l1 * math.sin(theta1) - (self.l2) * math.sin(theta1 + theta2), -(self.l2) * math.sin(theta1 + theta2)],
            [self.l1 * math.cos(theta1) + (self.l2) * math.cos(theta1 + theta2), (self.l2) * math.cos(theta1 + theta2)]
        ])

        x = (
        self.l1 * np.cos(theta1)
        + self.l2 * np.cos(theta1 + theta2)
        )

        y = (
            self.l1 * np.sin(theta1)
            + self.l2 * np.sin(theta1 + theta2)
        )

        r_est = math.sqrt(x*x + y*y)

        print(f'r = {r_est}')

        r = self.l1 + self.l2
        v = np.array([
            -np.sin(self.t),
            np.cos(self.t)
        ]) *  r

        lam = 0.1
        w = J.T @ np.linalg.inv(J @ J.T + lam**2 * np.eye(2)) @ v

        self.current_theta += w * self.dt
        self.t += self.dt

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['joint_1', 'joint_2']
        msg.position = [self.current_theta[0], self.current_theta[1]]
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = JointStateNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()