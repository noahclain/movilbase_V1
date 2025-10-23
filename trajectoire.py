import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64MultiArray

class Trajectoire(Node):

    def __init__(self):
        super().__init__('trajectoire_lin')
        self.publisher_ = self.create_publisher(Float64MultiArray, '/effort_controller/commands', 10)
        timer_period = 0.5  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.i = 0
    def timer_callback(self):
        msg = Float64MultiArray()
        if self.i <= 10 :
            msg.data = [0.0, 1.0, -1.0,]
        elif 10 < self.i <= 20:
            msg.data = [0.0, -1.0, 1.0]
        else :
            msg.data = [0.0, 0.0, 0.0]
        
        self.publisher_.publish(msg)
        self.get_logger().info('Publishing: "%s"' % msg.data)
        self.i += 1    

def main(args=None):
    rclpy.init(args=args)

    trajectoire_lin = Trajectoire()

    rclpy.spin(trajectoire_lin)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    trajectoire_lin.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()