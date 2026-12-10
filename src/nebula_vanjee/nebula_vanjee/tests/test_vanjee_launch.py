# Copyright 2026 yuhao
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""vanjee_eqm5_all.launch.xml 单容器编排与独立节点兜底回退结构测试。"""

import os

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.launch_description_sources import get_launch_description_from_any_launch_file
from launch.utilities import perform_substitutions
from launch_ros.actions import ComposableNodeContainer, Node, PushRosNamespace
from launch_ros.utilities import evaluate_parameters, make_namespace_absolute, prefix_namespace


LAUNCH_FILE = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', 'launch', 'vanjee_eqm5_all.launch.xml')
)

EXPECTED_LIDARS = [
    ('vanjee_front', '/sensing/lidar/front', 'Vanjee760_front.param.yaml'),
    ('vanjee_rear', '/sensing/lidar/rear', 'Vanjee760_rear.param.yaml'),
    ('vanjee_left', '/sensing/lidar/left', 'Vanjee750_left.param.yaml'),
    ('vanjee_right', '/sensing/lidar/right', 'Vanjee750_right.param.yaml'),
]


def _eval_launch(launch_args=None, outer_namespace=None):
    ld = get_launch_description_from_any_launch_file(LAUNCH_FILE)
    ctx = LaunchContext()
    if launch_args:
        ctx.launch_configurations.update(launch_args)

    containers = []
    standalone_nodes = []

    def _walk(entities, current_ctx):
        for entity in entities:
            if isinstance(entity, LaunchDescription):
                _walk(entity.entities, current_ctx)
                continue
            if isinstance(entity, DeclareLaunchArgument):
                entity.execute(current_ctx)
                continue
            cond = getattr(entity, 'condition', None)
            if cond is not None and not cond.evaluate(current_ctx):
                continue
            if isinstance(entity, PushRosNamespace):
                entity.execute(current_ctx)
                continue
            if isinstance(entity, GroupAction):
                saved_ns = current_ctx.launch_configurations.get('ros_namespace', None)
                try:
                    _walk(entity.get_sub_entities(), current_ctx)
                finally:
                    if saved_ns is None:
                        current_ctx.launch_configurations.pop('ros_namespace', None)
                    else:
                        current_ctx.launch_configurations['ros_namespace'] = saved_ns
                continue
            if isinstance(entity, ComposableNodeContainer):
                containers.append((entity, dict(current_ctx.launch_configurations)))
                continue
            if isinstance(entity, Node):
                standalone_nodes.append((entity, dict(current_ctx.launch_configurations)))
                continue
            sub = getattr(entity, 'get_sub_entities', None)
            if callable(sub):
                _walk(sub(), current_ctx)

    root = GroupAction([PushRosNamespace(outer_namespace), ld]) if outer_namespace else ld
    _walk([root], ctx)
    return ctx, containers, standalone_nodes


def _sub_str(ctx, value):
    if isinstance(value, str):
        return value
    return perform_substitutions(ctx, value)


def _node_cmd_info(ctx, node_action):
    pkg = _sub_str(ctx, node_action.node_package)
    exe = _sub_str(ctx, node_action.node_executable)
    raw_name = getattr(node_action, '_Node__node_name', None)
    raw_ns = getattr(node_action, '_Node__node_namespace', None)
    name = _sub_str(ctx, raw_name) if raw_name is not None else None
    ns = _sub_str(ctx, raw_ns) if raw_ns is not None else None
    return pkg, exe, name, ns


def test_default_single_container_four_components():
    _, containers, standalone_nodes = _eval_launch()
    assert len(containers) == 1, f'默认应仅启动 1 个组件容器，实际 {len(containers)}'
    assert len(standalone_nodes) == 0, f'默认不应启动独立节点，实际 {len(standalone_nodes)}'

    container, c_cfg = containers[0]
    c_ctx = LaunchContext()
    c_ctx.launch_configurations.update(c_cfg)
    pkg, exe, name, ns = _node_cmd_info(c_ctx, container)
    assert pkg == 'rclcpp_components'
    assert exe == 'component_container_mt'
    assert name == 'vanjee_container'
    assert name != 'pointcloud_container'
    assert ns == '/'

    descs = container._ComposableNodeContainer__composable_node_descriptions
    assert len(descs) == 4
    for desc, (exp_name, exp_ns, exp_yaml) in zip(descs, EXPECTED_LIDARS):
        assert _sub_str(c_ctx, desc.package) == 'nebula_vanjee'
        assert _sub_str(c_ctx, desc.node_plugin) == 'nebula::ros::VanjeeRosWrapper'
        assert _sub_str(c_ctx, desc.node_name) == exp_name
        resolved_ns = make_namespace_absolute(
            prefix_namespace(c_cfg.get('ros_namespace'), _sub_str(c_ctx, desc.node_namespace))
        )
        assert resolved_ns == exp_ns
        remaps = [(_sub_str(c_ctx, f), _sub_str(c_ctx, t)) for f, t in (desc.remappings or [])]
        assert ('vanjee_points', 'pointcloud_raw_ex') in remaps

        assert _sub_str(c_ctx, desc.parameters[0].param_file).endswith(exp_yaml)
        evaluated_params = evaluate_parameters(c_ctx, desc.parameters)
        assert any(isinstance(p, dict) and p.get('launch_hw') is True for p in evaluated_params)
        extra_args = {
            _sub_str(c_ctx, k): _sub_str(c_ctx, v)
            for item in (desc.extra_arguments or [])
            for k, v in item.items()
        }
        assert extra_args.get('use_intra_process_comms') == 'true'


def test_outer_push_ros_namespace_preserves_absolute_namespaces():
    _, containers, _ = _eval_launch(outer_namespace='/sensing')
    assert len(containers) == 1
    container, c_cfg = containers[0]
    c_ctx = LaunchContext()
    c_ctx.launch_configurations.update(c_cfg)
    _, _, _, container_ns = _node_cmd_info(c_ctx, container)
    assert container_ns == '/'

    descs = container._ComposableNodeContainer__composable_node_descriptions
    for desc, (_, exp_ns, _) in zip(descs, EXPECTED_LIDARS):
        resolved_ns = make_namespace_absolute(
            prefix_namespace(c_cfg.get('ros_namespace'), _sub_str(c_ctx, desc.node_namespace))
        )
        assert resolved_ns == exp_ns


def test_agnocast_container_override_and_offline_arg():
    _, containers, standalone_nodes = _eval_launch(
        launch_args={
            'container_pkg': 'agnocast_components',
            'container_exec': 'agnocast_component_container_mt',
            'launch_hw': 'false',
        }
    )
    assert len(containers) == 1
    assert len(standalone_nodes) == 0
    container, c_cfg = containers[0]
    c_ctx = LaunchContext()
    c_ctx.launch_configurations.update(c_cfg)
    pkg, exe, _, _ = _node_cmd_info(c_ctx, container)
    assert pkg == 'agnocast_components'
    assert exe == 'agnocast_component_container_mt'

    descs = container._ComposableNodeContainer__composable_node_descriptions
    assert len(descs) == 4
    for desc in descs:
        evaluated_params = evaluate_parameters(c_ctx, desc.parameters)
        assert any(isinstance(p, dict) and p.get('launch_hw') is False for p in evaluated_params)


def test_standalone_fallback_launches_minimal_nodes():
    _, containers, standalone_nodes = _eval_launch(launch_args={'standalone': 'true'})
    assert len(containers) == 0, f'standalone:=true 不应启动容器，实际 {len(containers)}'
    assert len(standalone_nodes) == 4, f'standalone:=true 应启动 4 个独立节点，实际 {len(standalone_nodes)}'

    for (node, n_cfg), (exp_name, exp_ns, _) in zip(standalone_nodes, EXPECTED_LIDARS):
        n_ctx = LaunchContext()
        n_ctx.launch_configurations.update(n_cfg)
        pkg, exe, name, _ = _node_cmd_info(n_ctx, node)
        assert pkg == 'nebula_vanjee'
        assert exe == 'vanjee_ros_wrapper_minimal'
        assert name == exp_name
        assert n_cfg.get('ros_namespace') == exp_ns
        remaps = [(_sub_str(n_ctx, f), _sub_str(n_ctx, t)) for f, t in (node._Node__remappings or [])]
        assert ('vanjee_points', 'pointcloud_raw_ex') in remaps
