#!/usr/bin/env python3
"""Task 1 mission entry point.

Runs the three Task 1 nodes in one process:

  * FormationNode  - shape generation + Hungarian target assignment
  * TrajectoryNode - minimum-jerk trajectories + CBF safety filter
  * WaveNode       - travelling-wave setpoints (idle unless motion:=wave)

Each node also has its own executable and can be run alone:

    ros2 run plutoserver formation_node
    ros2 run plutoserver trajectory_node
    ros2 run plutoserver wave_node

This file is the convenience "run everything" entry point used by
``task1_mission.launch.py``.
"""

import rclpy
from rclpy.executors import MultiThreadedExecutor

from plutoserver.formations import FormationNode
from plutoserver.trajectory import TrajectoryNode
from plutoserver.wave import WaveNode


def main(args=None):
    rclpy.init(args=args)
    nodes = []
    executor = None
    try:
        nodes.append(FormationNode())
        nodes.append(TrajectoryNode(default_motion="formation"))
        nodes.append(WaveNode(default_motion="formation"))

        executor = MultiThreadedExecutor(num_threads=4)
        for node in nodes:
            executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if executor is not None:
            executor.shutdown()
        for node in nodes:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
