import rclpy 
from rclpy.node import Node
from sensor_msgs.msg import Imu 
import math
from nav_msgs.msg import Odometry  


class Subscriber(Node):
    def __init__(self):
        super().__init__()
        self.prev_time = 0.0 
        self.ax = 0 
        self.ay = 0 
        self.az = 0
        self.wx= 0 
        self.wy= 0 
        self.wz= 0 
        self.ox = 0 
        self.oy = 0 
        self.oz = 0 
        self.ow = 0
        self.yaw= 0 
        self.ax_world = 0 
        self.ay_world = 0 
        self.current_time = 0.0
        self.dt =0 
        self.theta = 0 
        self.vx= 0 
        self.vy = 0 
        self.x = 0 
        self.y = 0 
        self.subscriber = self.create_subscription(Imu, "/imu", self.imu_callback, 10)
        self.publisher = self.create_publisher(Odometry , "/imuekf" , 10)
        
        

    def imu_callback(self,Imu):
       

        self.current_time = Imu.header.stamp.sec + Imu.header.stamp.nanosec*1e-9
        self.ax= Imu.linear_acceleration.x
        self.ay = Imu.linear_acceleration.y
        self.az= Imu.linear_acceleration.z

        self.wx = Imu.angular_velocity.x
        self.wy = Imu.angular_velocity.y
        self.wz= Imu.angular_velocity.z

        self.ox = Imu.orientation.x
        self.oy= Imu.orientation.y
        self.oz = Imu.orientation.z
        self.ow = Imu.orientation.w

        #get yaw from quuaternion /yaw can also be achieved by differetiating the angular velocity about z-axis 
        self.yaw = math.atan2((2*(self.ow*self.oz + self.ox*self.oy)), 1-2*((self.oy)**2+ (self.oz)**2))
        #convert local frame to global frame 
        
        self.ax_world = self.ax* math.cos(self.yaw) - self.ay*math.sin(self.yaw)
        self.ay_world = self.ax*math.sin(self.yaw) + self.ay*math.cos(self.yaw)
        # implement dead reckoning using IMU 
        if self.prev_time ==0 : 
            self.prev_time = self.current_time 
            return 
    
        self.dt = self.current_time - self.prev_time 
        self.prev_time = self.current_time 
        self.theta += self.wz*self.dt #rotation update 
        
        #velocity update 
        self.vx += self.ax_world*self.dt 
        self.vy += self.ay_world*self.dt 

        #position update 
        self.x += self.vx*self.dt 
        self.y += self.vy*self.dt

        self.get_logger().info(f"x:{self.x}, y:{self.y}, theta:{self.theta}, vx:{self.vx}, vy:{self.vy}, w:{self.wz}")
        
        pose_msg = Odometry()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = "odom"
        pose_msg.child_frame_id = "base_link"
        pose_msg.pose.pose.position.x = self.x
        pose_msg.pose.pose.position.y = self.y 
        pose_msg.pose.pose.position.z = 0 

        pose_msg.pose.pose.orientation.x= self.ox
        pose_msg.pose.pose.orientation.y = self.oy
        pose_msg.pose.pose.orientation.z = self.oz
        pose_msg.pose.pose.orientation.w = self.ow
        pose_msg.twist.twist.linear.x = self.vx
        pose_msg.twist.twist.linear.y = self.vy 
        pose_msg.twist.twist.linear.z = 0 
        pose_msg.twist.twist.angular.z= self.wz 

        self.publisher.publish(pose_msg)
def main():
    rclpy.init()
    imu_Node = Subscriber()
    rclpy.spin(imu_Node)
    imu_Node.destroy_node()
    rclpy.shutdown()

if __name__== "__main__":
    main ()    

        
    
