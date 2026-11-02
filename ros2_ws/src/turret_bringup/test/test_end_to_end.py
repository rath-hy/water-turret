"""End-to-end: sim (fake camera + turret) -> planning -> patrol -> sim.

The turret starts facing away from a single target, has to scan to find it,
track it, and hit it with the simulated water stream.
"""

import os

from turret_common.testing import RosHarness
from turret_patrol.patrol_node import PatrolNode
from turret_planning.planning_node import PlanningNode
from turret_sim.sim_node import SimNode

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'turret.yaml')


def test_turret_finds_and_hits_target():
    # Overrides must be node-scoped (node:param): the YAML's per-node sections
    # beat a global "-p param:=value".
    args = ['--ros-args', '--params-file', CONFIG,
            '-p', 'patrol:armed:=true',
            '-p', 'sim:target_positions:=[-1.0, 2.0, 0.1]',   # behind and to the left
            '-p', 'sim:respawn_on_hit:=false', '-p', 'sim:seed:=1']
    with RosHarness(args) as ros:
        sim = ros.add(SimNode())
        ros.add(PlanningNode())
        ros.add(PatrolNode())
        assert ros.spin_until(lambda: sum(sim.world.hits) > 0, timeout=15.0), \
            'turret never hit the target'
