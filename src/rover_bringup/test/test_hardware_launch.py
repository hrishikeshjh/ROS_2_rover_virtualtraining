# Copyright 2026 Hrishikesh Jha
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
"""Static launch-graph checks for the real-hardware bring-up launch file."""

import importlib.util
from pathlib import Path

from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node


LAUNCH_PATH = Path(__file__).resolve().parents[1] / 'launch' / 'hardware.launch.py'
FORBIDDEN_PACKAGES = {
    'ros_gz_sim',
    'ros_gz_bridge',
    'ros_gz',
    'rover_gazebo',
    'controller_manager',
    'gz_ros2_control',
}


def _load_launch_module():
    spec = importlib.util.spec_from_file_location('rover_hardware_launch', LAUNCH_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _launch_description():
    module = _load_launch_module()
    return module.generate_launch_description()


def _default_value_text(value):
    if value is None:
        return None
    if isinstance(value, str):
        return value
    if isinstance(value, (list, tuple)):
        return ''.join(_default_value_text(v) for v in value)
    return str(getattr(value, 'text', value))


def test_hardware_launch_defaults_to_wall_clock_time():
    ld = _launch_description()
    declared = {
        entity.name: _default_value_text(entity.default_value)
        for entity in ld.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    assert declared['use_sim_time'] == 'false'
    assert declared['enable_microros_agent'] == 'false'
    assert declared['map'].endswith('apartment_map.yaml')


def test_hardware_launch_has_no_gazebo_or_bridge_nodes():
    ld = _launch_description()
    nodes = [entity for entity in ld.entities if isinstance(entity, Node)]
    packages = {node.node_package for node in nodes}
    executables = {node.node_executable for node in nodes}

    leaked = packages & FORBIDDEN_PACKAGES
    assert not leaked, f'Gazebo/bridge package leaked: {leaked}'
    assert 'parameter_bridge' not in executables
    assert 'robot_state_publisher' in packages
    assert 'rover_mission' in packages

    includes = [entity for entity in ld.entities if isinstance(entity, IncludeLaunchDescription)]
    for include in includes:
        location = str(include.launch_description_source.location).replace('\\', '/')
        assert 'sim.launch.py' not in location
        assert 'gazebo' not in location.lower()
        assert 'costmap_filters' not in location or 'navigation' in location


def test_hardware_launch_includes_optional_microros_agent():
    ld = _launch_description()
    agent_nodes = [
        entity
        for entity in ld.entities
        if isinstance(entity, Node) and entity.node_executable == 'micro_ros_agent'
    ]
    assert len(agent_nodes) == 1
    agent = agent_nodes[0]
    assert agent.node_package == 'micro_ros_agent'
    assert agent.condition is not None


def test_hardware_launch_autonomy_stack_nodes_present():
    ld = _launch_description()
    executables = {
        entity.node_executable
        for entity in ld.entities
        if isinstance(entity, Node)
    }
    expected = {
        'robot_state_publisher',
        'mission_executive',
        'semantic_map_server',
        'amcl_recovery',
        'web_dashboard',
    }
    assert expected.issubset(executables)
    assert 'person_detector' in executables
    assert 'rviz2' in executables
