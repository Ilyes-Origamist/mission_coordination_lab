#!/usr/bin/env python3

import rospy
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import Pose


class ObstacleSpawner:
    def __init__(self):
        rospy.init_node('obstacle_spawner', anonymous=True)
        rospy.loginfo('Initialized ObstacleSpawner object')
        # Get parameters
        self.obstacles_x = rospy.get_param('~obstacles_x', [])
        self.obstacles_y = rospy.get_param('~obstacles_y', [])
        self.radii = rospy.get_param('~radii', [])
        print(f'Loaded parameters: x={self.obstacles_x}, y={self.obstacles_y}, radii={self.radii}')
        
        rospy.loginfo(f'Loaded parameters: x={self.obstacles_x}, y={self.obstacles_y}, radii={self.radii}')
        
        # Validate parameters
        if len(self.obstacles_x) != len(self.obstacles_y) or len(self.obstacles_x) != len(self.radii):
            rospy.logerr('Parameter lengths do not match!')
            return
        
        if len(self.obstacles_x) == 0:
            rospy.logwarn('No obstacles to spawn. Exiting.')
            return

        # Wait for spawn service
        rospy.loginfo('Waiting for /gazebo/spawn_sdf_model service...')
        rospy.wait_for_service('/gazebo/spawn_sdf_model')
        self.spawn_service = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)
        rospy.loginfo('Spawning obstacles...')
        # Spawn obstacles
        self.spawn_obstacles()
        rospy.loginfo('Finished spawning process.')

    def generate_cylinder_sdf(self, radius, height=0.5):
        """Generate SDF for a cylinder obstacle"""
        sdf = f'''<?xml version="1.0"?>
<sdf version="1.6">
  <model name="obstacle">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <geometry>
          <cylinder>
            <radius>{radius}</radius>
            <length>{height}</length>
          </cylinder>
        </geometry>
      </collision>
      <visual name="visual">
        <geometry>
          <cylinder>
            <radius>{radius}</radius>
            <length>{height}</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.8 0.2 0.2 1</ambient>
          <diffuse>0.8 0.2 0.2 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>'''
        return sdf
    
    def spawn_obstacles(self):
        """Spawn all obstacles"""
        for i in range(len(self.obstacles_x)):
            x = self.obstacles_x[i]
            y = self.obstacles_y[i]
            radius = self.radii[i]
            
            rospy.loginfo(f'Attempting to spawn obstacle_{i} at ({x}, {y}) with radius {radius}')
            
            # Create pose
            pose = Pose()
            pose.position.x = x
            pose.position.y = y
            pose.position.z = 0.25  # Half of cylinder height
            
            # Call service
            try:
                model_xml = self.generate_cylinder_sdf(radius)
                rospy.loginfo(f'Generated SDF for obstacle_{i}')
                
                response = self.spawn_service(
                    model_name=f'obstacle_{i}',
                    model_xml=model_xml,
                    robot_namespace='',
                    initial_pose=pose,
                    reference_frame='world'
                )
                
                if response.success:
                    rospy.loginfo(f'SUCCESS: Spawned obstacle_{i} - {response.status_message}')
                else:
                    rospy.logerr(f'FAILED to spawn obstacle_{i}: {response.status_message}')
                    
                rospy.sleep(0.5)  # Small delay between spawns
                
            except rospy.ServiceException as e:
                rospy.logerr(f'Service call failed for obstacle_{i}: {e}')
            except Exception as e:
                rospy.logerr(f'Unexpected error spawning obstacle_{i}: {e}')


if __name__ == '__main__':
    try:
        spawner = ObstacleSpawner()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
