import rospy
from tf.transformations import euler_from_quaternion
import numpy as np
from geometry_msgs.msg import Pose2D
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry

class EKF:
    def __init__(self):
       rospy.init_node('listener',anonymous=True) #anonymous true technically not needed
    
       #initializing a subcriber onto the wheel velocities and then onto the steering angle
       rospy.Subscriber("/vesc/odom", Odometry, self.wheel_callback)
       rospy.Subscriber("/vesc/low_level/ackermann_cmd_mux/output", AckermannDriveStamped, self.steering_callback)
       #initializing an orbslam d435 subscriber
       rospy.Subscriber("/vins_estimator/odometry", Odometry, self.camera_pose_callback)

       #publishing robot pose
       self.pose_pub = rospy.Publisher('/ekf_pose', Pose2D, queue_size=1)
       
       #initializing the values for the velocities of the wheels and also the steering
       self.P=np.eye(4)
       self.Q=np.eye(4)*0.005
       self.wheel_velocities=0.0
       self.steering_angle=0
       self.curr_state=np.zeros([4])
       self.dt=0.05
       self.wheel_base = 0.25
       
       self.timer = rospy.Timer(rospy.Duration(self.dt), self.predict_callback)
       
       # orb tracking check
       self.last_orb_pose=None
       
    def predict_callback(self, event):
        self.predict()
        
       
    def wheel_callback(self,data):
        self.wheel_velocities=data.twist.twist.linear.x

        self.update_encoder()
        
    def steering_callback(self,data):
        self.steering_angle = data.drive.steering_angle
        
    def camera_pose_callback(self, data):

        q=data.pose.pose.orientation
        roll,pitch,yaw=euler_from_quaternion([q.x,q.y,q.z,q.w])
        curr=(data.pose.pose.position.x, data.pose.pose.position.y, yaw)


        if self.last_orb_pose is not None:
            dx=curr[0]-self.last_orb_pose[0]
            dy=curr[1]-self.last_orb_pose[1]
            dyaw = np.arctan2(np.sin(curr[2] - self.last_orb_pose[2]),np.cos(curr[2] - self.last_orb_pose[2]))
            self.update_camera(dx,dy,dyaw)
        self.last_orb_pose=curr

            
        
    def predict(self):
        # updating position estimate using motion model
        v_linear = self.curr_state[3]
        theta=self.curr_state[2]
        theta_new=theta+(v_linear/self.wheel_base)*np.tan(self.steering_angle)*self.dt
        theta_mid=(theta+theta_new)/2 #calculating the midpoint of heading between movement timesteps    
        self.curr_state[0]+=(v_linear*np.cos(theta_mid))*self.dt
        self.curr_state[1]+=(v_linear*np.sin(theta_mid))*self.dt
        self.curr_state[2]=np.arctan2(np.sin(theta_new),np.cos(theta_new))
        
        # calculating the jacobians with state respect to state
        A=np.eye(4)
        A[0][2]=-v_linear*np.sin(theta_mid)*self.dt
        A[1][2]=v_linear*np.cos(theta_mid)*self.dt
        A[0, 3] = np.cos(theta_mid) * self.dt
        A[1, 3] = np.sin(theta_mid) * self.dt
        A[2, 3] = np.tan(self.steering_angle) / self.wheel_base * self.dt
        
        #calculating the uncertainity Covariance matrix
        self.P=np.linalg.multi_dot([A,self.P,A.T])+self.Q
        
    
    def update_camera(self,dx,dy,dtheta):
        H=np.diag([1,1,1,0])[:3]
        R=np.diag([0.05**2,0.05**2,0.02**2])
        Z=np.array([self.curr_state[0]+dx,self.curr_state[1]+dy,self.curr_state[2]+dtheta])
        self.update(H,R,Z)
        
    def update_encoder(self):
        v_linear = self.wheel_velocities
        H = np.array([[0,0,0,1]])
        R = np.array([[0.05**2]])
        Z = np.array([v_linear])
        self.update(H, R, Z)
        
    def update(self,H,R,Z):
        # update stuff here
        # calculating the kalman gain, which is the scale for the innovation term
        K=np.linalg.multi_dot([self.P,H.T,np.linalg.inv(np.linalg.multi_dot([H,self.P,H.T])+R)])
        # finding the innovation term multiplied by the kalman gain and updating our state measurement
        self.curr_state=self.curr_state+K@(Z-H@self.curr_state)
        # scaling down the uncertainty Covariance
        self.P=(np.eye(4)-K@H)@self.P
        
        msg = Pose2D(x=self.curr_state[0], y=self.curr_state[1], theta=self.curr_state[2])
        self.pose_pub.publish(msg)
              
       
       
if __name__ == "__main__": 
    Localizer=EKF()
    rospy.spin()