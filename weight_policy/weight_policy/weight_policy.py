#!/home/ktingos/.venvs/planner-ppo/bin/python

import rclpy
import time

from rclpy.node import Node
from planner_interfaces.msg import DynamicWeights
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from planner_interfaces.msg import Metrics
from weight_policy.policy_utils import PolicyUtils
from message_filters import Subscriber, ApproximateTimeSynchronizer

from typing import Optional
from pathlib import Path
from stable_baselines3 import PPO

class WeightPolicy(Node):
    def __init__(self):
        super().__init__("weight_policy")

        models_dir = Path.home() / "ros2/colcon_ws/src/ros2_dwa_pso/weight_policy/models"
        self.model = PPO.load(
            str(models_dir / "planner_ppo"),
            device='cpu'
        )

        self.utils: PolicyUtils = PolicyUtils()

        self.odom: Optional[Odometry] = None
        self.scan: Optional[LaserScan] = None
        self.metrics: Optional[Metrics] = None

        self._scan_sub = Subscriber(self, LaserScan, '/scan/normalized')
        self._odom_sub = Subscriber(self, Odometry, '/odom')

        self._ats = ApproximateTimeSynchronizer(
            [self._scan_sub, self._odom_sub,],
            queue_size=10,
            slop=0.1
        )
        self._ats.registerCallback(self.sync_callback)
        self._metrics_sub = self.create_subscription(
            Metrics,
            "planner_metrics",
            self.metrics_callback,
            10
        )

        self.pub = self.create_publisher(
            DynamicWeights,
            "dynamic_weights",
            10
        )
        self._timer = self.create_timer(
            1.0,
            self.timer_callback
        )

    def timer_callback(self):
        if self.odom is None or self.scan is None:
            return
        
        obs = self.utils.construct_obs(
            self.odom,
            self.scan,
            self.metrics
        )

        action, _ = self.model.predict(
            obs,
            deterministic=True
        )

        weights: DynamicWeights = self.utils.map_actions(
            action
        )

        self.pub.publish(weights)

    def sync_callback(self, scan_msg: LaserScan, odom_msg: Odometry):
        self.odom = odom_msg
        self.scan = scan_msg

    def metrics_callback(self, msg: Metrics):
        self.metrics = msg


def main(args=None):
    rclpy.init(args=args)

    weight_policy = WeightPolicy()

    rclpy.spin(weight_policy)

    weight_policy.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()