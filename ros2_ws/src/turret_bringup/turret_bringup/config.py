"""Config loading for the launch files.

Why this exists: ROS parameter precedence is surprising. A node-specific
section in a params file (`perception: marker_size: 0.15`) beats a dict or `-p` passed
alongside it, because those are applied as wildcard (`/**`) parameters. So a
launch argument like marker_size:=0.05 would silently lose. Instead, launch files
merge their overrides into the node's own section and write a temporary copy.
"""

import tempfile

import yaml


def load(path):
    with open(path) as f:
        return yaml.safe_load(f) or {}


def with_overrides(path, overrides):
    """Copy of the config at `path` with {node: {param: value}} merged in.

    Returns the path of a temporary YAML file to hand to the nodes.
    """
    config = load(path)
    for node, params in overrides.items():
        section = config.setdefault(node, {}).setdefault('ros__parameters', {})
        section.update(params)
    out = tempfile.NamedTemporaryFile('w', prefix='turret_', suffix='.yaml', delete=False)
    with out:
        yaml.safe_dump(config, out)
    return out.name
