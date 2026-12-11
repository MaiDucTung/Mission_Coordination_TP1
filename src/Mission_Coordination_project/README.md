# Mission Coordination project

Starter code of the Mission Coordination lab (M2 SAAS, Université d'Évry Paris-Saclay).

Three simulated robots must reach their own flag (robot_1 to flag_1, robot_2 to flag_2,
robot_3 to flag_3) as fast as possible, without colliding. The lab uses ROS 1 Noetic and
Gazebo 11.

## Packages

| Package | Content |
| --- | --- |
| `evry_project_description` | the arena (`worlds/lev1.world`), the robot model with its front sonar, the flag and obstacle models, and `simu_robot.launch` |
| `evry_project_plugins` | the Gazebo plugin that provides the service `/distanceToFlag` |
| `evry_project_strategy` | `nodes/agent.py`, where you write your strategy, and `launch/agent.launch` |

## Installation

On The Construct (RDS), create a ROS Noetic rosject, then in a terminal, one line after the other:

```bash
cd ~/catkin_ws/src && git clone <link of this repository> Mission_Coordination_project
cd ~/catkin_ws && catkin_make && source ~/catkin_ws/devel/setup.bash
chmod +x ~/catkin_ws/src/Mission_Coordination_project/evry_project_strategy/nodes/agent.py
```

## Running

Terminal 1, the simulation (keep it running):

```bash
roslaunch evry_project_description simu_robot.launch
```

Terminal 2, the agents (`nbr_robot` from 1 to 3):

```bash
roslaunch evry_project_strategy agent.launch nbr_robot:=1
```

## Interface of a robot

| Name | Type | Content |
| --- | --- | --- |
| `/robot_i/odom` | `nav_msgs/Odometry` | pose of robot i |
| `/robot_i/sensor/sonar_front` | `sensor_msgs/Range` | front sonar, range 5 m |
| `/robot_i/cmd_vel` | `geometry_msgs/Twist` | linear velocity in [-2, 2] m/s, angular velocity in [-1, 1] rad/s |
| `/distanceToFlag` | `evry_project_plugins/DistanceToFlag` | distance between a pose and a flag |

The flag positions are read when Gazebo loads the world. To move a flag, edit
`worlds/lev1.world` (or a copy, selected with `env:=<name>`) and restart the simulation.
