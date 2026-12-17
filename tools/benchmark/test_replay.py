"""Run with the built workspace sourced, no external ROS processes required."""
import json
from pathlib import Path

import pytest

from fixture import inputs
from replay import DEFAULT, parameters


def test_recorded_layout_and_handoff():
    case = json.loads(DEFAULT.read_text())
    cfg = parameters(case, 'recorded', None)
    data = inputs(case, cfg)
    assert cfg['pick.pick_order'] == [2, 4, 5]
    assert cfg['robot.velocity_scaling'] == cfg['robot.acceleration_scaling'] == 1.
    assert data['bench.start0'][2] == pytest.approx(-.2057743)
    assert data['bench.start1'] == data['bench.start2'] == [0.] * 6 + [.01]
    assert len([k for k in data if k.startswith('bench.pose')]) == 6
    assert json.loads(Path(__file__).with_name('baseline-2128.json').read_text())['input'] == case


def test_single_change_preserves_inputs():
    case = json.loads(DEFAULT.read_text())
    old = parameters(case, 'recorded', None)
    new = parameters(case, 'recorded', 'pick.pregrasp_distance=0.11')
    assert old == dict(new, **{'pick.pregrasp_distance': .12})
    assert inputs(case, old) == inputs(case, new)
    with pytest.raises(ValueError):
        parameters(case, 'recorded', 'pick.storage_timeout=2')
    case['layout']['poses'].pop()
    with pytest.raises(ValueError):
        inputs(case, old)


def test_experiments_are_cumulative():
    from replay import STAGE_KEYS, model_parts
    case = json.loads(DEFAULT.read_text())
    b00, b01, b03, b04 = [parameters(case, 'recorded', None, name)
                           for name in ('B00', 'B01', 'B03', 'B04')]
    assert b01 == {**b00, 'pick.time_priority': True}
    assert b03 == {**b01, 'pick.parallel_open': True, 'bench.legacy_gripper': False}
    assert b04 == {**b03, 'bench.stage_experiment': True, **dict.fromkeys(STAGE_KEYS, 1.)}
    raw = dict(open=1., pregrasp=2., approach=1., close=1., extract=2.)
    assert sum(model_parts(raw, True, .3).values()) == pytest.approx(5.3)
    assert sum(model_parts(raw, False).values()) == 7.


def test_stage_scaling_inherits_and_is_independent():
    case = json.loads(DEFAULT.read_text())
    cfg = parameters(case, 'recorded', 'robot.velocity_scaling=0.7', 'B04')
    assert cfg['pick.approach_velocity_scaling'] == cfg['pick.extract_velocity_scaling'] == .7
    cfg = parameters(case, 'recorded', 'pick.approach_acceleration_scaling=0.7', 'B04')
    assert cfg['pick.approach_acceleration_scaling'] == .7
    assert cfg['pick.extract_acceleration_scaling'] == cfg['pick.approach_velocity_scaling'] == 1.
    for value in ('0', '1.1', 'false'):
        with pytest.raises(ValueError):
            parameters(case, 'recorded', 'pick.gripper_velocity_scaling=' + value, 'B04')


def test_switch_timeline():
    from replay import model_parts, switch_timeline
    parts = model_parts(dict(open=1., pregrasp=2., approach=1., close=1., extract=2.), True, .3)
    events = switch_timeline(parts)
    assert events['open_command_s'] == events['pregrasp_start_s'] == 0.
    assert events['close_command_s'] == 3.
    assert events['extract_start_s'] == pytest.approx(3.3)


def test_offline_limits_and_scales():
    from replay import apply_limits
    case = json.loads(DEFAULT.read_text())
    cfg = parameters(case, 'recorded', None, 'B04')
    before = inputs(case, cfg)
    apply_limits(cfg, '1,1,1.5,1,1,1', '2', ['approach=.5,.75', 'extract=.75,1'])
    prefix = 'robot_description_planning.joint_limits.'
    assert cfg[prefix+'link_3_joint.max_velocity'] == 1.5
    assert cfg[prefix+'link_4_joint.max_velocity'] == 1
    assert cfg[prefix+'link_6_joint.max_acceleration'] == 2
    assert cfg['pick.approach_velocity_scaling'] == .5
    assert cfg['pick.approach_acceleration_scaling'] == .75
    assert cfg['pick.extract_velocity_scaling'] == .75
    assert cfg['pick.pregrasp_velocity_scaling'] == 1
    assert inputs(case, cfg) == before


@pytest.mark.parametrize('v,a,scale', [('nan', None, []), ('1,2', None, []),
                                       (None, '0', []), (None, None, ['wrong=1,1']),
                                       (None, None, ['approach=1,1.1']),
                                       (None, None, ['extract=.2,1']*2)])
def test_bad_limits(v, a, scale):
    from replay import apply_limits
    with pytest.raises(ValueError):
        apply_limits({}, v, a, scale)


def test_peaks_use_per_joint_limits_and_successful_runs(tmp_path):
    from trajectory_stats import peak_stats
    path = tmp_path/'peaks.csv'
    text = 'stage,run,slot,joint,scale_v,scale_a,limit_v,limit_a,peak_v,peak_a\n'
    for stage in ('pregrasp', 'approach', 'extract'):
        text += f'{stage},1,4,J1,1,1,2,2,1.6,2\n'
        text += f'{stage},1,4,J2,1,1,1,1,.9,1.1\n'
        text += f'{stage},2,4,J3,1,1,1,1,3,3\n'
    path.write_text(text)
    stats = peak_stats(path, {1})['approach']
    assert stats['v']['peak'] == 1.6
    assert stats['v']['ratio'] == .9
    assert stats['a']['ratio'] == 1.1
    assert stats['a']['joint'] == 'J2'


def test_expanded_fixed_stage_scaling():
    from sweep import expanded
    items = list(expanded())
    assert len(items) == len({name for name, *_ in items}) == 42
    assert {(v, a) for _, v, a, _ in items} == {
        (v, a) for v in (1, 1.5, 2, 3, 4, 5) for a in (2, 3, 4, 5, 6, 8, 10)}
    for _, _, _, scales in items:
        assert scales == {'pregrasp': (.85, 1), 'approach': (.5, 1), 'extract': (.75, 1)}
    assert {(v, a) for _, v, a, _ in expanded(True)} == {(3, 5), (2, 6), (5, 10)}


def test_planning_cases_isolate_the_variable():
    from planning import cases
    from replay import apply_limits
    from sweep import TRIM_SCALES
    case = json.loads(DEFAULT.read_text())
    scales = [f'{k}={v},{a}' for k, (v, a) in TRIM_SCALES.items()]

    def config(change):
        cfg = parameters(case, 'recorded', change, 'B04')
        apply_limits(cfg, '2', '2', scales)
        return cfg

    control = config(None)
    tests = dict(cases(control))
    assert len(tests) == 23
    assert tests == dict(cases(case['parameters']))
    for spec in tests.values():
        cfg = config(spec)
        assert [k for k in cfg if cfg[k] != control.get(k)] == [spec.split('=')[0]]
        assert inputs(case, cfg) == inputs(case, control)
        assert cfg['pick.jump_threshold'] == 4.
        assert cfg['pick.max_joint_step_deg'] == 10.


def test_current_uses_only_robot_scaling():
    from replay import STAGE_KEYS
    case = json.loads(DEFAULT.read_text())
    case['parameters']['pick.approach_velocity_scaling'] = .25
    for profile in ('recorded', 'main'):
        cfg = parameters(case, profile, None, 'current')
        assert cfg['robot.velocity_scaling'] == cfg['robot.acceleration_scaling'] == 1.
        assert not set(cfg).intersection(STAGE_KEYS)
        assert 'bench.stage_experiment' not in cfg
        slow = parameters(case, profile, 'robot.velocity_scaling=0.4', 'current')
        assert slow == {**cfg, 'robot.velocity_scaling': .4}
