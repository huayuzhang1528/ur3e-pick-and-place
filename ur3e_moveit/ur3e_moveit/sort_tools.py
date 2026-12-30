"""Sorts the tools like ur3e_vision, with MoveIt planning the transit moves around obstacles.

    ros2 launch ur3e_moveit sort.launch.py
"""

from ur3e_vision.sort_tools import SortTools, main as run
from ur3e_vision.tools import TOOLS

from .planner import MoveItPlanner
from .scene import held_box, load_scene

TOOL = {tool.name: tool for tool in TOOLS}


class SortToolsAroundObstacles(SortTools):
    def __init__(self):
        super().__init__()
        self.declare_parameter('scene', '')
        scene = load_scene(self.get_parameter('scene').value or None)
        self.moveit = MoveItPlanner(self, self.wait_for, scene)

    def wait_until_ready(self):
        super().wait_until_ready()
        self.moveit.connect()

    def task_for(self, target):
        cfg = super().task_for(target)
        cfg['held'] = held_box(TOOL[target.name], target.x, target.y, target.yaw, cfg['table_z'])
        return cfg

    def plan(self, cfg, q_start):
        return self.moveit.replan(super().plan(cfg, q_start), cfg['held'])

    def plan_home(self, q):
        return self.moveit.replan([super().plan_home(q)])[0]


def main():
    run(SortToolsAroundObstacles)


if __name__ == '__main__':
    main()
