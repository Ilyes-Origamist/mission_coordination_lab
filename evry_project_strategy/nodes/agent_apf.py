#!/usr/bin/env python3
from matplotlib.pylab import angle
import rospy
from geometry_msgs.msg import Twist, Pose2D, PoseStamped
from sensor_msgs.msg import Range
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion, quaternion_from_euler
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

        # Other robots' positions
        self.other_robots = {
            'robot_1': {'x': 0.0, 'y': 0.0},
            'robot_2': {'x': 0.0, 'y': 0.0},
            'robot_3': {'x': 0.0, 'y': 0.0}
        }

        # Subscribe to own odometry
        rospy.Subscriber(self.robot_name + "/odom", Odometry, self.callbackPose)
        
        # Subscribe to other robots' odometry
        for robot in ['robot_1', 'robot_2', 'robot_3']:
            if robot != self.robot_name:
                rospy.Subscriber(robot + "/odom", Odometry, 
                               lambda msg, r=robot: self.callbackOtherRobotPose(msg, r))
        
        self.cmd_vel_pub = rospy.Publisher(
            self.robot_name + "/cmd_vel", Twist, queue_size=1)
        self.force_pub = rospy.Publisher(
            self.robot_name + "/force_vector", PoseStamped, queue_size=1)
        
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

    def callbackOtherRobotPose(self, msg, robot_name):
        """Callback function for other robots' positions
        
        Args:
            msg (Odometry): Odometry message from another robot
            robot_name (str): Name of the other robot
        """
        self.other_robots[robot_name]['x'] = msg.pose.pose.position.x
        self.other_robots[robot_name]['y'] = msg.pose.pose.position.y

    def get_other_robot_position(self, robot_name):
        """Get position of another robot
        
        Args:
            robot_name (str): Name of the robot
            
        Returns:
            numpy.array: 2x1 position vector
        """
        pos = self.other_robots[robot_name]
        return np.reshape(np.array([pos['x'], pos['y']]), (-1, 1))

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

    def set_commands(self, linear, angular):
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

    def compute_potential_field(self, obstacles, pg, k_att=1.0, k_rep=10.0, d0=3.0):
        """Compute the potential field at the robot's current position.

        Args:
            obstacles (list of tuples): List of (x, y) positions of obstacles.
            k_att (float): Attractive potential gain.
            k_rep (float): Repulsive potential gain.
            d0 (float): Distance threshold for repulsive potential.

        Returns:
            float: Total potential at the robot's position.
        """
        # Robot position as numpy array
        p = np.array([self.x, self.y])
        
        # Goal position - flatten if necessary
        if isinstance(pg, np.ndarray):
            pg_flat = pg.flatten()
        else:
            pg_flat = np.array(pg)

        # Attractive force
        F_att = k_att * (pg_flat - p)

        # Repulsive force
        F_rep = np.array([0.0, 0.0])
        
        for obstacle in obstacles:
            obs_pos = np.array([obstacle.x, obstacle.y])
            diff = p - obs_pos
            d = np.linalg.norm(diff) - obstacle.radius
            
            if d < d0 and d > 0.01:  # Avoid division by zero
                rospy.loginfo(f'Obstacle nearby for robot {self.robot_name} at distance {d:.2f}')
                direction = diff / d
                magnitude = k_rep * (1.0/d - 1.0/d0) / (d)
                F_rep += magnitude * direction

        # Total force
        F = F_att + F_rep
        return F

    def publish_force_vector(self, force):
        """Publish the force vector as a pose for visualization in RViz
        
        Args:
            force (numpy.array): Force vector [fx, fy]
        """
        pose_msg = PoseStamped()
        pose_msg.header.stamp = rospy.Time.now()
        pose_msg.header.frame_id = "world"
        
        # Position: robot's current position
        pose_msg.pose.position.x = self.x
        pose_msg.pose.position.y = self.y
        pose_msg.pose.position.z = 0.5
        
        # Orientation: direction of force vector
        force_angle = np.arctan2(force[1], force[0])
        quaternion = quaternion_from_euler(0, 0, force_angle)
        pose_msg.pose.orientation.x = quaternion[0]
        pose_msg.pose.orientation.y = quaternion[1]
        pose_msg.pose.orientation.z = quaternion[2]
        pose_msg.pose.orientation.w = quaternion[3]
        
        self.force_pub.publish(pose_msg)

# ---------------------------
# Repulsion from other agents
# ---------------------------
def rep(p_i, p_j, th):
    """
    Repulsive force on agent at p_i caused by agent at p_j.
    p_i, p_j are 2x1 numpy vectors.
    th is the influence distance.
    Returns 2x1 vector.
    """
    v = p_i - p_j
    d = float(np.linalg.norm(v))

    if d <= 1e-9 or d > th:
        return np.zeros((2, 1))

    # Direction away from p_j
    dir_vec = v / d

    # Potential-field style repulsion (smooth, strong at close range)
    # You can tune this formula if needed
    mag = (1.0 / d - 1.0 / th) / (d ** 2)

    return mag * dir_vec


# ---------------------------------------
# Repulsion from cylindrical obstacles
# (circle in 2D: center c, radius r)
# ---------------------------------------
def rep_cylinder(p, c, r, th):
    """
    Repulsive force on position p from a cylindrical obstacle.

    p: 2x1 robot position
    c: 2x1 obstacle center
    r: obstacle radius
    th: influence distance measured from the obstacle boundary

    We compute distance to boundary:
        d_boundary = p - c - r
    """
    v = p - c
    d_center = float(np.linalg.norm(v))

    if d_center <= 1e-9:
        # Extremely rare numeric case: push strongly in arbitrary direction
        return np.array([[1.0], [0.0]]) * 1e3

    # Distance from obstacle surface
    d_boundary = d_center - r

    # No effect if outside influence zone
    if d_boundary > th:
        return np.zeros((2, 1))

    # Clamp to avoid blow-up inside/very near obstacle
    d_boundary = max(d_boundary, 1e-3)

    # Direction away from obstacle center
    dir_vec = v / d_center

    # Potential-field style repulsion from boundary
    mag = (1.0 / d_boundary - 1.0 / th) / (d_boundary ** 2)

    return mag * dir_vec


def run_demo():
    """Main loop"""
    robot_name = rospy.get_param("~robot_name")
    robot = Robot(robot_name)
    print(f"Robot : {robot_name} is starting..")

    # Gains (your original)
    katt = 0.1
    krep = 20
    th = 30
    kw = 0.75

    # Obstacle gains (NEW - tune as needed)
    kobs = 25      # strength of obstacle repulsion
    th_obs = 25    # influence distance from obstacle boundary

    # Load obstacles from parameters
    obstacles_x = rospy.get_param("/obstacle_spawner/obstacles_x", [])
    obstacles_y = rospy.get_param("/obstacle_spawner/obstacles_y", [])
    radii = rospy.get_param("/obstacle_spawner/radii", [])

    obstacles = []
    for i in range(len(obstacles_x)):
        obstacles.append({
            "c": np.reshape(np.array([obstacles_x[i], obstacles_y[i]]), (-1, 1)),
            "r": radii[i]
        })

    # Flags (your original)
    flag1 = np.reshape(np.array([-21.21320344,  21.21320344]), (-1, 1))
    flag2 = np.reshape(np.array([ 21.21320344,  21.21320344]), (-1, 1))
    flag3 = np.reshape(np.array([  0.0,        -30.0]),        (-1, 1))

    # Helper to sum obstacle forces
    def obstacle_force(p):
        Fobs = np.zeros((2, 1))
        for obs in obstacles:
            Fobs += rep_cylinder(p, obs["c"], obs["r"], th_obs)
        return Fobs

    # Wait for odometry data from other robots
    rospy.sleep(2.0)

    while not rospy.is_shutdown():
        # Current position of this robot
        p_self = np.reshape(np.array([robot.x, robot.y]), (-1, 1))
        
        # Get positions of other robots from subscribed topics
        p1 = robot.get_other_robot_position('robot_1')
        p2 = robot.get_other_robot_position('robot_2')
        p3 = robot.get_other_robot_position('robot_3')

        distance, _ = robot.getPolarCoordinatesFlag()
        robot_id = int(robot_name[-1])

        # -------------------
        # Strategy + forces
        # -------------------
        if robot_id == 1:
            Frep_agents = np.zeros((2, 1))
            Fatt = katt * (flag1 - p_self)
            Frep_obs = kobs * obstacle_force(p_self)
            F = Fatt + Frep_obs
        elif robot_id == 2:
            Frep_agents = krep * rep(p_self, p1, th)
            Fatt = katt * (flag2 - p_self)
            Frep_obs = kobs * obstacle_force(p_self)
            F = Fatt + Frep_agents + Frep_obs
        else:
            Frep_agents = krep * rep(p_self, p1, th) + krep * rep(p_self, p2, th)
            Fatt = katt * (flag3 - p_self)
            Frep_obs = kobs * obstacle_force(p_self)
            F = Fatt + 0.5 * Frep_agents + Frep_obs

        # Publish force for visualization
        robot.publish_force_vector(F.flatten())

        # -------------------
        # Control law
        # -------------------
        angl_error = -robot.yaw + np.arctan2(F[1], F[0])
        velocity = np.linalg.norm(F, 2) * np.cos(angl_error)
        angle = kw * angl_error

        if distance < 0.02:
            angle = 0

        print(f"{robot_name} Distance to Flag = ", distance)
        print(f"{robot_name} Repulsive Force (agents) = ", Frep_agents.flatten())
        print(f"{robot_name} Repulsive Force (obstacles) = ", Frep_obs.flatten())

        # Finishing by publishing the desired speed.
        # DO NOT TOUCH.
        robot.set_commands(velocity, angle)
        rospy.sleep(0.5)

if __name__ == "__main__":
    print("Running ROS..")
    rospy.init_node("Robot", anonymous=True)
    run_demo()

