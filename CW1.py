from geometry_msgs.msg import Pose, PoseArray, Quaternion, Point
from . pf_base import PFLocaliserBase
from . util import rotateQuaternion, getHeading
import math

import random
import pf_localisation.util

class PFLocaliser(PFLocaliserBase):
       
    def __init__(self, logger, clock):
        # ----- Call the superclass constructor
        super().__init__(logger, clock)
        
        # ----- Set motion model parameters
        self.ODOM_ROTATION_NOISE = 0.1  # Odometry model rotation noise
        self.ODOM_TRANSLATION_NOISE = 0.3 # Odometry model x axis (forward) noise
        self.ODOM_DRIFT_NOISE = 0.3  # Odometry model y axis (side-to-side) noise 
        # ----- Sensor model parameters
        self.NUMBER_PREDICTED_READINGS = 60  # Number of readings to predict

    def initialise_particle_cloud(self, initialpose):
        #200 particles, higher noise for initialising cloud
        num_particles = 200
        position_noise = 0.8
        yaw_noise = 0.5

        cloud = PoseArray()
        cloud.header.frame_id = "map"
        cloud.header.stamp = self._clock.now().to_msg()

        #add noise to initial pose
        for _ in range(num_particles):
            p = Pose()
            p.position.x = initialpose.pose.pose.position.x + random.gauss(0, position_noise)
            p.position.y = initialpose.pose.pose.position.y + random.gauss(0, position_noise)
            p.position.z = initialpose.pose.pose.position.z

            p.orientation = pf_localisation.util.rotateQuaternion(initialpose.pose.pose.orientation, random.gauss(0, yaw_noise))

            cloud.poses.append(p)

        self.particlecloud = cloud
        self.initialpose = initialpose

        return cloud

    def update_particle_cloud(self, scan):
        """
        This should use the supplied laser scan to update the current
        particle cloud. i.e. self.particlecloud should be updated.
        
        :Args:
            | scan (sensor_msgs.msg.LaserScan): laser scan to use for update
        """
        old_particles = self.particlecloud.poses
        weights = []
        
        #get weights for particles
        for p in old_particles:
            w = self.sensor_model.get_weight(scan, p)
            weights.append(w)

        total_weight = sum(weights)
        
        if total_weight == 0:
            self.initialise_particle_cloud(self.initialpose)
            return
        
        #normalise weights
        weights = [w / total_weight for w in weights]
        
        cumulative = []
        csum = 0.0
        for w in weights:
            csum += w
            cumulative.append(csum)
        
        new_cloud = PoseArray()
        new_cloud.header.frame_id = "map"
        new_cloud.header.stamp = self._clock.now().to_msg()
        num_particles = len(old_particles)
        
        #10% random particles for kidnapped robot
        num_random = int(0.1 * num_particles)

        num_resampled = num_particles - num_random
        
        for _ in range(num_resampled):
            r = random.random()
            
            chosen = old_particles[-1]
            for i, c in enumerate(cumulative):
                if r <= c:
                    chosen = old_particles[i]
                    break
            
            p = Pose()
            p.position.x = chosen.position.x + random.gauss(0, self.ODOM_TRANSLATION_NOISE)
            p.position.y = chosen.position.y + random.gauss(0, self.ODOM_DRIFT_NOISE)
            p.position.z = chosen.position.z
            
            yaw_noise = random.gauss(0, self.ODOM_ROTATION_NOISE)
            p.orientation = rotateQuaternion(chosen.orientation, yaw_noise)
            new_cloud.poses.append(p)
        
        #add random particles across the map
        for _ in range(num_random):
            p = Pose()
            p.position.x = random.uniform(1, 29)
            p.position.y = random.uniform(1, 29)
            p.position.z = 0.0
            
            random_yaw = random.uniform(-math.pi, math.pi)
            p.orientation = rotateQuaternion(Quaternion(w=1.0), random_yaw)
            new_cloud.poses.append(p)
        
        self.particlecloud = new_cloud

    def estimate_pose(self):
        """
        This should calculate and return an updated robot pose estimate based
        on the particle cloud (self.particlecloud).
        
        :Return:
            | (geometry_msgs.msg.Pose) robot's estimated pose.
        """
        particles = self.particlecloud.poses
        if len(particles) == 0:
            return Pose()
        
        #get mean position
        mean_x = sum(p.position.x for p in particles) / len(particles)
        mean_y = sum(p.position.y for p in particles) / len(particles)
        mean_z = sum(p.position.z for p in particles) / len(particles)
        
        sum_sin = 0.0
        sum_cos = 0.0
        
        #use circular mean for getting orientation
        for p in particles:
            yaw = getHeading(p.orientation)
            sum_sin += math.sin(yaw)
            sum_cos += math.cos(yaw)
        
        mean_yaw = math.atan2(sum_sin, sum_cos)
        mean_orientation = rotateQuaternion(Quaternion(w=1.0), mean_yaw)
        
        estimated = Pose()
        estimated.position.x = mean_x
        estimated.position.y = mean_y
        estimated.position.z = mean_z
        estimated.orientation = mean_orientation
        
        return estimated