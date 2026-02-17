import rclpy 
from rclpy.node import Node 
from sensor_msgs.msg import Imu 


class Subscriber(Node):
    def __init__(self):
        super().__init__()
        self.subsriber = self.create_subscription(Imu, "/imu", 10, self.imu_callback, 10)
        self.publisher = self.create_publisher(Imu, "/imuekf" , 10)
    
    def imu_callback(self):
        ax= Imu.linear_acceleration.x
        ay = Imu.linear_acceleration.y
        az= Imu.linear_acceleration.z

        wx = Imu.anguar_velocity.x
        wy = Imu.angular_velocity.y
        wz= Imu.angular_velocity.z

        ox = Imu.orientation.x
        oy= Imu.orientation.y
        oz = Imu.orientation.z

        

        
        

        
    
