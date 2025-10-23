import rclpy
from rclpy.node import Node
import numpy as np
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState 

class PIcontroller(Node):

    def __init__(self):
        super().__init__('pi_controller')
        # Initialisation 
        self.kp = 0.5
        self.ki = 0.001
        self.error = np.zeros(3)
        self.joint_velocity = np.zeros(3)
        self.velocity_cible = np.array([0.0, 0.2, -0.2])

        self.subscribers = self.create_subscription(JointState, '/joint_states', self.listener_callback, 10)
        self.publisher_ = self.create_publisher(Float64MultiArray, '/effort_controller/commands', 10)
        
        timer_period = 0.1  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)

    def listener_callback(self, msg):
        if len(msg.velocity) >= 3:
                self.joint_velocity = np.array(msg.velocity[0:3])

    def timer_callback(self):
        error = self.velocity_cible - self.joint_velocity
        self.error += error * 0.1  # Integral term with dt = 0.1s
        self.error = np.clip(self.error, -10.0, 10.0)
        self.get_logger().info(f"Vitesse mesurée: {self.joint_velocity}, cible: {self.velocity_cible}, erreur: {error}")
        effort = self.kp * error + self.ki * self.error
        # effort = np.clip(effort, -1.0, 1.0)
        msg = Float64MultiArray()
        msg.data = effort.tolist()
        self.publisher_.publish(msg)
        self.get_logger().info('Publishing effort: "%s"' % msg.data)

def main(args=None):
    rclpy.init(args=args)

    pi_controller = PIcontroller()

    rclpy.spin(pi_controller)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    pi_controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()