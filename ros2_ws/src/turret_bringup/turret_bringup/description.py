"""Turret URDF, generated from the same config the solver uses.

Building the URDF from config/turret.yaml (pivot height, nozzle length,
elevation limits) means RViz always draws the turret the planner thinks it
has; there's no second copy of the geometry to keep in sync.
"""

import math

from turret_common import frames

from turret_bringup import config as config_io

URDF_TEMPLATE = """<?xml version="1.0"?>
<robot name="water_turret">
  <material name="grey"><color rgba="0.5 0.5 0.5 1"/></material>
  <material name="dark"><color rgba="0.2 0.2 0.2 1"/></material>
  <material name="blue"><color rgba="0.2 0.4 0.9 1"/></material>

  <link name="{base_link}">
    <visual>
      <origin xyz="0 0 -0.02"/>
      <geometry><cylinder radius="0.09" length="0.04"/></geometry>
      <material name="dark"/>
    </visual>
  </link>

  <joint name="{azimuth}" type="continuous">
    <parent link="{base_link}"/>
    <child link="{turret_base}"/>
    <axis xyz="0 0 1"/>
  </joint>

  <link name="{turret_base}">
    <visual>
      <origin xyz="0 0 0.01"/>
      <geometry><cylinder radius="0.07" length="0.02"/></geometry>
      <material name="grey"/>
    </visual>
    <visual>
      <origin xyz="0 0 {post_center}"/>
      <geometry><box size="0.03 0.06 {post_height}"/></geometry>
      <material name="grey"/>
    </visual>
    <visual>
      <!-- marks "forward" (+x) on the platform -->
      <origin xyz="0.06 0 0.025"/>
      <geometry><box size="0.02 0.01 0.01"/></geometry>
      <material name="blue"/>
    </visual>
  </link>

  <joint name="{elevation}" type="revolute">
    <parent link="{turret_base}"/>
    <child link="{barrel}"/>
    <origin xyz="0 0 {pivot_height}"/>
    <!-- about -y so that a positive angle raises the nozzle -->
    <axis xyz="0 -1 0"/>
    <limit lower="{lower}" upper="{upper}" effort="1" velocity="5"/>
  </joint>

  <link name="{barrel}">
    <visual>
      <origin xyz="{barrel_center} 0 0" rpy="0 1.5708 0"/>
      <geometry><cylinder radius="0.012" length="{barrel_length}"/></geometry>
      <material name="blue"/>
    </visual>
  </link>
</robot>
"""


def make_urdf(pivot_height: float, nozzle_length: float,
              min_elevation_deg: float = -90.0, max_elevation_deg: float = 90.0) -> str:
    barrel_length = max(nozzle_length, 0.03)
    post_height = max(pivot_height, 0.02)
    return URDF_TEMPLATE.format(
        base_link=frames.BASE_LINK, turret_base=frames.TURRET_BASE, barrel=frames.BARREL,
        azimuth=frames.AZIMUTH_JOINT, elevation=frames.ELEVATION_JOINT,
        pivot_height=pivot_height, post_height=post_height, post_center=post_height / 2,
        barrel_length=barrel_length, barrel_center=barrel_length / 2,
        lower=math.radians(min_elevation_deg), upper=math.radians(max_elevation_deg))


def urdf_from_config(config_path: str) -> str:
    """Build the URDF from config/turret.yaml (the /** and planning sections)."""
    config = config_io.load(config_path)
    shared = config.get('/**', {}).get('ros__parameters', {})
    planning = config.get('planning', {}).get('ros__parameters', {})
    return make_urdf(shared.get('pivot_height', 0.10), shared.get('nozzle_length', 0.08),
                     planning.get('min_elevation_deg', -90.0),
                     planning.get('max_elevation_deg', 90.0))
