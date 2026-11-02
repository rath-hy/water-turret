import os
import xml.etree.ElementTree as ET

import pytest

from turret_bringup.description import make_urdf, urdf_from_config

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'turret.yaml')


def test_urdf_is_valid_xml_with_both_joints():
    root = ET.fromstring(make_urdf(0.12, 0.09, -20.0, 60.0))
    joints = {j.get('name'): j for j in root.iter('joint')}
    assert set(joints) == {'azimuth', 'elevation'}
    assert joints['elevation'].find('origin').get('xyz') == '0 0 0.12'


def test_urdf_from_shipped_config():
    root = ET.fromstring(urdf_from_config(CONFIG))
    limit = [j for j in root.iter('joint') if j.get('name') == 'elevation'][0].find('limit')
    assert float(limit.get('upper')) == pytest.approx(1.0472, abs=1e-3)   # 60 deg


def test_config_overrides_land_in_node_section():
    from turret_bringup import config as config_io
    path = config_io.with_overrides(CONFIG, {'patrol': {'armed': True}, 'hardware': {'port': ''}})
    merged = config_io.load(path)
    assert merged['patrol']['ros__parameters']['armed'] is True
    assert merged['hardware']['ros__parameters']['port'] == ''
    assert merged['planning'] == config_io.load(CONFIG)['planning']   # rest untouched
