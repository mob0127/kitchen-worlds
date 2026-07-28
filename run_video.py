# Xiao : 新增文件，用于本仓库对上游的扩展。
from __future__ import print_function
import sys
from os.path import join, abspath, dirname
RD = abspath(dirname(__file__))
sys.path.extend([join(RD), join(RD, 'pddlstream'), join(RD, 'pybullet_planning'), join(RD, 'lisdf')])

from cogarch_tools.cogarch_run import run_agent
from cogarch_tools.processes.pddlstream_agent import PDDLStreamAgent
from leap_tools.hierarchical_agent import HierarchicalAgent

problem = "test_kitchen_chicken_soup"

run_agent(
    agent_class=HierarchicalAgent,
    config='config_dovsg.yaml',
    problem=problem,
    observation_model='dovsg',
    record_mp4=True,
    viewer=False,
    monitoring=False,
)
