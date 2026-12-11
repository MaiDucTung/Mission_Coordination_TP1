#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist, Pose2D
from sensor_msgs.msg import Range
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion

from evry_project_plugins.srv import DistanceToFlag
import math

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

    def getDistanceToFlag(self):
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
            return result.distance
        except rospy.ServiceException as e:
            print("Service call failed: %s" % e)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

class PID:
    def __init__(self, kp, ki, kd, out_min, out_max, i_max=1.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_min, self.out_max, self.i_max = out_min, out_max, i_max
        self.integral = 0.0
        self.prev_err = None

    def update(self, err, dt):
        if dt <= 0:
            dt = 1e-3
        self.integral += err * dt
        self.integral = max(-self.i_max, min(self.i_max, self.integral))  # anti-windup
        deriv = 0.0 if self.prev_err is None else (err - self.prev_err) / dt
        self.prev_err = err
        out = self.kp * err + self.ki * self.integral + self.kd * deriv
        return max(self.out_min, min(self.out_max, out))


def drive_straight(robot, rate, length):
    x0, y0, _ = robot.get_robot_pose()
    while not rospy.is_shutdown():
        x, y, _ = robot.get_robot_pose()
        if math.hypot(x - x0, y - y0) >= length:
            break
        robot.set_speed_angle(1.0, 0.0)
        rate.sleep()
    robot.set_speed_angle(0.0, 0.0)
    rospy.sleep(0.5)


def turn_to(robot, rate, target):
    while not rospy.is_shutdown():
        _, _, yaw = robot.get_robot_pose()
        err = wrap(target - yaw)
        if abs(err) < 0.03:
            break
        robot.set_speed_angle(0.0, 2.0 * err)
        rate.sleep()
    robot.set_speed_angle(0.0, 0.0)
    rospy.sleep(0.5)


def locate_flag(robot, rate, leg=4.0):
    """Trilateration from 3 non-collinear points."""
    x, y, yaw = robot.get_robot_pose()
    p1 = (x, y, float(robot.getDistanceToFlag()))
    drive_straight(robot, rate, leg)
    x, y, yaw = robot.get_robot_pose()
    p2 = (x, y, float(robot.getDistanceToFlag()))
    turn_to(robot, rate, wrap(yaw + math.pi / 2))
    drive_straight(robot, rate, leg)
    x, y, yaw = robot.get_robot_pose()
    p3 = (x, y, float(robot.getDistanceToFlag()))

    (x1, y1, d1), (x2, y2, d2), (x3, y3, d3) = p1, p2, p3
    a11, a12 = 2 * (x2 - x1), 2 * (y2 - y1)
    a21, a22 = 2 * (x3 - x1), 2 * (y3 - y1)
    b1 = d1**2 - d2**2 + x2**2 - x1**2 + y2**2 - y1**2
    b2 = d1**2 - d3**2 + x3**2 - x1**2 + y3**2 - y1**2
    det = a11 * a22 - a12 * a21
    return (b1 * a22 - b2 * a12) / det, (a11 * b2 - a21 * b1) / det


def run_demo():
    """Main loop"""
    robot_name = rospy.get_param("~robot_name")
    robot = Robot(robot_name)
    print(f"Robot : {robot_name} is starting..")

    rate = rospy.Rate(20)
    rospy.sleep(1.0)

    STOP_DIST = 0.15

    fx, fy = locate_flag(robot, rate)
    print(f"{robot_name} estimated flag position: ({fx:.2f}, {fy:.2f})")

    # Linear PID on distance: far -> saturates at 2.0, close -> slows to 0
    pid_lin = PID(kp=0.6, ki=0.02, kd=0.3, out_min=0.0, out_max=2.0, i_max=2.0)
    # Angular PD on heading error
    pid_ang = PID(kp=2.0, ki=0.0, kd=0.2, out_min=-1.0, out_max=1.0)

    t_prev = rospy.get_time()
    while not rospy.is_shutdown():
        now = rospy.get_time()
        dt = now - t_prev
        t_prev = now

        x, y, yaw = robot.get_robot_pose()
        distance = math.hypot(fx - x, fy - y)   # from estimated flag (fast, no service lag)
        sonar = robot.get_sonar()

        if distance < STOP_DIST:
            robot.set_speed_angle(0.0, 0.0)
            print(f"{robot_name} stopped at flag (d = {distance:.2f})")
            break

        err_ang = wrap(math.atan2(fy - y, fx - x) - yaw)
        angle = pid_ang.update(err_ang, dt)

        if abs(err_ang) > 0.5:
            velocity = 0.0
            pid_lin.integral = 0.0
        else:
            velocity = pid_lin.update(distance, dt)
            velocity *= max(0.2, 1.0 - abs(err_ang))

        # safety
        if sonar < 1.5 and distance > 3.0:
            velocity, angle = 0.0, 1.0

        print(f"{robot_name} d={distance:.2f} v={velocity:.2f} w={angle:.2f}")
        robot.set_speed_angle(velocity, angle)
        rate.sleep()

    robot.set_speed_angle(0.0, 0.0)


if __name__ == "__main__":
    print("Running ROS..")
    rospy.init_node("Controller", anonymous=True)
    run_demo()
