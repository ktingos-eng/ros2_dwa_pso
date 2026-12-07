import io
import os
import yaml
import math
import numpy as np

from numpy.typing import NDArray
from planner_interfaces.msg import DynamicWeights
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from planner_interfaces.msg import Metrics

from ament_index_python.packages import get_package_share_directory

class PolicyUtils:
    def __init__(self):
        self._w_step = 0.1
        self._w_min = 0.1
        self._w_max = 10.0

        yaml_file = os.path.join(
            get_package_share_directory('ros2_dwa_pso'),
            'config/params.yaml'
        )

        with io.open(yaml_file,'r') as stream:
            params = yaml.safe_load(stream)
            self.params = params['dwa_pso_planner']['ros__parameters']
        
        self.WEIGHTS_DEF = {
            'w_head': self.params['heading_weight'],
            'w_vel': self.params['velocity_weight'],
            'w_prog': self.params['progress_weight'],
            'w_clear': self.params['clearence_weight']
        }

        self._ACT_LIMITS = self._calculate_action_limits(self.WEIGHTS_DEF)

    def construct_obs(
        self, odom: Odometry,
        scan: LaserScan,
        metrics: Metrics = None
    ) -> dict:
        if metrics is None:
            dis_goal, theta_goal = self._calculate_metrics(odom)
            return {
                'velocity': np.array(
                    [odom.twist.twist.linear.x,
                     odom.twist.twist.angular.z],
                    dtype=np.float32
                ),
                'heading': np.array(
                    [theta_goal],
                    dtype=np.float32
                ),
                'distance': np.array(
                    [dis_goal],
                    dtype=np.float32
                ),
                'scan': np.array(
                    scan.ranges,
                    dtype=np.float32
                )
            }
        else:
            return {
                'velocity': np.array(
                    [odom.twist.twist.linear.x,
                     odom.twist.twist.angular.z],
                    dtype=np.float32
                ),
                'heading': np.array(
                    [metrics.theta_goal],
                    dtype=np.float32
                ),
                'distance': np.array(
                    [metrics.dis_goal],
                    dtype=np.float32
                ),
                'scan': np.array(
                    scan.ranges,
                    dtype=np.float32
                )
            }

    def map_actions(self, action: NDArray[np.int64]) -> DynamicWeights:
        weights = self.WEIGHTS_DEF.copy()

        it = 0
        n_act = dict()
        for key, lims in self._ACT_LIMITS.items():
            n_act[key] = lims['min'] + action[it]
            it+=1

        for key, w0 in self.WEIGHTS_DEF.items():
            n = n_act[key]
            weights[key] = w0 + n * self._w_step

        return DynamicWeights(
            **{key: float(value) for key, value in weights.items()}
        )

    def _calculate_action_limits(self, w: dict) -> dict:
        # Lowest possible weights: weight step s
        # Reduction limit for weight w: -(w/s-1)
        min_tick = round(self._w_min / self._w_step)
        max_tick = round(self._w_max / self._w_step)

        wl = {}
        for key, value in w.items():
            base_tick = round(value / self._w_step)
            wl[key] = {
                'min': min_tick - base_tick,
                'max': max_tick - base_tick,
            }
        return wl

    def _calculate_metrics(self, odom: Odometry) -> tuple[float, float]:
        dx = self.params['goal_x'] - odom.pose.pose.position.x
        dy = self.params['goal_y'] - odom.pose.pose.position.y
        q = odom.pose.pose.orientation

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y**2 + q.z**2)
        )

        dis_goal = math.hypot(dx, dy)
        theta_goal = math.atan2(dy, dx) - yaw
        theta_goal = math.atan2(math.sin(theta_goal), math.cos(theta_goal))

        return dis_goal, theta_goal