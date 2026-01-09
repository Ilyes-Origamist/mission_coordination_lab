#!/usr/bin/env python3
from matplotlib.pylab import angle
import rospy
from geometry_msgs.msg import Twist, Pose2D
from sensor_msgs.msg import Range
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion
import numpy as np
from evry_project_plugins.srv import DistanceToFlag


class Robot:
    def __init__(self, robot_name):
        """Constructor of the class Robot
        The required publishers / subscribers are created.
        The attributes of the class are initialized

        Args:
            robot_name (str): Name of the robot, like robot_1, robot_2 etc. To be used for your subscriber and publisher with the robot itself
        """
        self.speed = 0.0
        self.angle = 0.0
        self.sonar = 0.0  # Sonar distance
        self.x, self.y = 0.0, 0.0  # coordinates of the robot
        self.yaw = 0.0  # yaw angle of the robot
        self.robot_name = robot_name
        self.kp = [0.5, 0.2]
        self.ki = [0.0, 0.0]
        self.kd = [0.0, 0.0]
        self.error = [0.0, 0.0]
        self.integral = [0.0, 0.0]
        self.previous_error = [0.0, 0.0]
        self.dt = 0.1  # time interval

        '''Listener and publisher'''

        rospy.Subscriber(self.robot_name + "/sensor/sonar_front",
                         Range, self.callbackSonar)
        rospy.Subscriber(self.robot_name + "/odom",
                         Odometry, self.callbackPose)
        self.cmd_vel_pub = rospy.Publisher(
            self.robot_name + "/cmd_vel", Twist, queue_size=1)
        
    def callbackSonar(self, msg):
        """Callback function that gets the data coming from the ultrasonic sensor

        Args:
            msg (Range): Message that contains the distance separating the US sensor from a potential obstacle
        """
        self.sonar = msg.range

    def get_sonar(self):
        """Method that returns the distance separating the ultrasonic sensor from a potential obstacle
        """
        return self.sonar

    def callbackPose(self, msg):
        """Callback function that gets the data coming from the ultrasonic sensor

        Args:
            msg (Odometry): Message that contains the coordinates of the agent
        """
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        quaternion = msg.pose.pose.orientation
        quaternion_list = [quaternion.x,
                           quaternion.y, quaternion.z, quaternion.w]
        roll, pitch, yaw = euler_from_quaternion(quaternion_list)
        self.yaw = yaw

    def get_robot_pose(self):
        """Method that returns the position and orientation of the robot"""
        return self.x, self.y, self.yaw

    def constraint(self, val, min=-2.0, max=2.0):
        """Method that limits the linear and angular velocities sent to the robot

        Args:
            val (float): [Desired velocity to send
            min (float, optional): Minimum velocity accepted. Defaults to -2.0.
            max (float, optional): Maximum velocity accepted. Defaults to 2.0.

        Returns:
            float: Limited velocity whose value is within the range [min; max]
        """
        # DO NOT TOUCH
        if val < min:
            return min
        if val > max:
            return max
        return val

    def set_speed_angle(self, linear, angular):
        """Method that publishes the proper linear and angular velocities commands on the related topic to move the robot

        Args:
            linear (float): desired linear velocity
            angular (float): desired angular velocity
        """
        cmd_vel = Twist()
        cmd_vel.linear.x = self.constraint(linear)
        cmd_vel.angular.z = self.constraint(angular, min=-1, max=1)
        self.cmd_vel_pub.publish(cmd_vel)


    def getPolarCoordinatesFlag(self):
        """Get the distance separating the agent from a flag. The service 'distanceToFlag' is called for this purpose.
        The current position of the robot and its id should be specified. The id of the robot corresponds to the id of the flag it should reach


        Returns:
            float: the distance separating the robot from the flag
        """
        rospy.wait_for_service('/distanceToFlag')
        try:
            service = rospy.ServiceProxy('/distanceToFlag', DistanceToFlag)
            pose = Pose2D()
            pose.x = self.x
            pose.y = self.y
            # int(robot_name[-1]) corresponds to the id of the robot. It is also the id of the related flag
            result = service(pose, int(self.robot_name[-1]))
            return result.distance, result.angle
        except rospy.ServiceException as e:
            print("Service call failed: %s" % e)

    def PID_controller(self):
        control = [0.0, 0.0]
        distance, angle = self.getPolarCoordinatesFlag()
        self.error = [distance, angle]
        for i in range(2):
            self.integral[i] += self.error[i] * self.dt
            derivative = (self.error[i] - self.previous_error[i]) / self.dt if self.dt > 0 else 0.0
            control[i] = self.kp[i] * self.error[i] + self.ki[i] * self.integral[i] + self.kd[i] * derivative
            self.previous_error[i] = self.error[i]
        return control

    def getError(self):
        return self.error

def run_demo(): 
    """Main loop""" 
    robot_name = rospy.get_param("~robot_name") 
    robot = Robot(robot_name) 
    print(f"Robot : {robot_name} is starting..") 

    robot_id = int(robot_name[-1])
    kv = 0.1
    kw = 0.5
    goal_tolerance = 0.02
    flag1 = np.reshape(np.array([-21.21320344,21.21320344]),(-1,1))
    flag2 = np.reshape(np.array([21.21320344,21.21320344]),(-1,1)) 
    flag3 = np.reshape(np.array([0,-30]),(-1,1))

    # Timing
    time_delay = int(robot_name[-1]) * 3
    rospy.sleep(time_delay) 
    # Strategy  
    while not rospy.is_shutdown():

        # Get the polar coordinates of the flag
        distance, angle = robot.getPolarCoordinatesFlag()
        # Get the current location of the robot
        robot_location = np.reshape(np.array([robot.x,robot.y]),(-1,1))   
        # Select the corresponding flag
        robot_id=int(robot_name[-1])     

        if robot_id == 1:    
            flag = flag1      
        elif robot_id == 2:       
            flag = flag2       
        else:         
            flag = flag3
        # position and orientation error
        error = flag - robot_location       
        angl_error = - robot.yaw + np.arctan2(error[1], error[0])  
        # compute desired velocity and angle (commands) using proportional control       
        velocity = kv * np.linalg.norm(error,2) * np.cos(angl_error)          
        angle = kw * (angl_error)
        # stop when close to the flag
        if distance < goal_tolerance:           
            angle = 0
        # print(f"{robot_name} distance to flag = ", distance)                 
        # Finishing by publishing the desired speed.         
        # DO NOT TOUCH.        
        robot.set_speed_angle(velocity, angle)        
        rospy.sleep(0.5)

if __name__ == "__main__":
    print("Running ROS..")
    rospy.init_node("Controller", anonymous=True)
    run_demo()