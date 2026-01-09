
# Mission Coordination Lab 
By Ilyes Chaabeni (20253284), Abdullah QAWOUQ (20255710) and Alhadi ZIDAN (20257465).


## Main Features
- Modified the Gazebo flag plugin to return polar coordinates of the flag with respect to the robot pose (distance + bearing instead of just distance).
- Used Proportional or PID controller (with choice) for the timing strategy (Q8), with orientation control, but without obstacle avoidance.
- Implemented one robust strategy: artificial potential field for obstacles avoidance (including other robots) with proportional controller using flag polar coordinates.

## Setup and Run
After starting a ROS master, launch Gazebo simulation. We provided two launch files inside `./evry_project_description/launch`:

- `simu_robot.launch` (original): spawns the three robots without obstacles.
-  `simu_robot_obs.launch`: spawns the robots and cylindrical obstacles, defined in the file: `/evry_project_description/config/obstacles_params.yaml`.     

The obstacles parameters are $X$, $Y$ positions and radius $R$ in three vectors in the form: 
```yaml
obstacle_spawner:
  obstacles_x: [X_obs_1, X_obs_2, ..., X_obs_n]
  obstacles_y: [Y_obs_1, Y_obs_2, ..., Y_obs_n]
  radii: [R_obs_1, R_obs_2, ..., R_obs_n]
```
Then launch the strategy using launch files located in `evry_project_strategy/launch`.

### Strategy 0: Timing with Proportional/PID Controller 
- This strategy works from any starting pose (position and orientation), even when the robots are not facing their flags.     
- We use proportional controller in `agent_q8_timing_prop.py` and PID in `agent_q8_timing_pid.py` for both the position and orientation of the robots with respect to the flags. 
- When the robot is very close to the flag (distance < 0.02), angle correction stops. The robot will automatically stop with the controller.
- The timing strategy does not support obstacle avoidance feature.   

Launch Gazebo simulation without obstacles:
```sh
roslaunch evry_project_description simu_robot.launch
```
Then launch the main program:
```sh
roslaunch evry_project_strategy strat0_timing.launch
```
This runs the script `agent_q8_timing_prop.py` which uses a proportional controller (which is sufficient). You can change it to run `agent_q8_timing_pid.py` instead which uses a PID controller.

### Strategy 1: Artificial Potential Field
This strategy allows each robot to: 
- Avoid known static obstacles (loaded from the .yaml file as ROS parameters in the `rosparam` server).
- Avoid the other robots (it subscribes to the other robots `/odom` topics).
- Reach the corresponding flag even if it is dynamic (not tested yet).

**Features**        
- Decentralized control (each robot runs independently)
- Real-time obstacle detection via sonar
- Force vector visualization published for RViz

Launch Gazebo simulation with the cylindrical obstacles:
```sh
roslaunch evry_project_description simu_robot_obs.launch
```
Then launch the main program:
```sh
roslaunch evry_project_strategy strat1_apf.launch
```


## Strategy Description
The method uses potential field and computes the sum of attractive forces (drive the robot to the goal) and repulsive forces (larger when closer to obstacles).
$$
F = F_{\text{att}} + F_{\text{rep}}
$$
### 1. **Potential Field Method**
- **Attractive Force**: Pulls each robot toward its goal (flag position)
  - `F_att = k_att × (goal - current_position)`
- **Repulsive Forces**: Pushes robots away from:
  - Other agents using `rep()` function with influence distance threshold
  - Cylindrical obstacles using `rep_cylinder()` function

### 2. **Robot-Specific Strategies**
Each robot follows a different coordination strategy:

- **Robot 1**: Pure goal-seeking + obstacle avoidance (leader)
  - `F = F_attractive + F_obstacle`
  
- **Robot 2**: Goal-seeking + repulsion from Robot 1 + obstacle avoidance
  - `F = F_attractive + F_repulsion(robot1) + F_obstacle`
  
- **Robot 3**: Goal-seeking + repulsion from Robots 1 & 2 + obstacle avoidance
  - `F = F_attractive + 0.5×F_repulsion(robot1,robot2) + F_obstacle`

### 3. **Control Architecture**
- **Force-to-Motion Mapping**: Combined force vector converted to:
  - Linear velocity proportional to force magnitude
  - Angular velocity proportional to angular error between robot heading and force direction
$$
\begin{aligned}
e_\theta & = \text{atan2}(F_y, F_x) \\
v_c & = ||F|| \, \cos e_\theta \\
\theta_c & = K_\omega \, e_\theta
\end{aligned}
$$
which is done in the code snipped
```python
angl_error = - robot.yaw + np.arctan2(F[1], F[0])
velocity = np.linalg.norm(F, 2) * np.cos(angl_error)
angle = kw * angl_error
```

### 4. **Information Flow**
- Each robot subscribes to other robots' odometry data
- Maintains updated positions of all agents in `other_robots` dictionary
- Uses ROS service to get distance/angle to assigned flag

### 5. **Key Features**
- Decentralized control (each robot runs independently)
- Real-time obstacle detection via sonar
- Force vector visualization published for RViz
- Distance-based thresholds prevent division-by-zero and limit influence ranges

This approach ensures **collision-free navigation** while maintaining **goal-oriented behavior** through careful tuning of attractive/repulsive gains.




### Key Differences and Improvements

|  | Strategy 0 | Strategy 1 |
|---------|------------------------|----------------|
| **File** | `agent_q8_timing.py` | `agent_apf.py` |
| **Control Method** | Proportional control / PID | Potential field forces |
| **Multi-robot Awareness** | ❌ No inter-robot communication | ✅ Subscribes to other robots |
| **Obstacle Avoidance** | ❌ No (unused sonar) | ✅ Repulsive forces from obstacles |
| **Coordination** | Time-delayed starts only | Active repulsion between agents |
