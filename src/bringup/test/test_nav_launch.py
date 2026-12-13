from datetime import datetime
import importlib.util
from pathlib import Path
import sys

from launch import LaunchContext, LaunchDescription, LaunchService
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessIO
from launch.events.process import ProcessExited, ProcessIO
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
import pytest

from bringup import run_log


NAV_LAUNCH = Path(__file__).resolve().parents[1] / 'launch/nav.launch.py'


def _load_nav_entry():
    spec = importlib.util.spec_from_file_location('nav_launch', NAV_LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _launch_actions(**overrides):
    entry = _load_nav_entry()
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    for action in entry.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
        elif isinstance(action, OpaqueFunction):
            return context, action.execute(context)
    pytest.fail('Missing launch setup action')


def _as_string(value, context):
    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


def _make_map_dir(tmp_path):
    map_dir = tmp_path / 'map_run'
    map_dir.mkdir(parents=True)
    (map_dir / 'map.pcd').write_text('VERSION .7\n', encoding='utf-8')
    return map_dir


def test_create_run_dir_handles_same_second_collision_and_invalid_base(tmp_path):
    def fixed_now():
        return datetime(2026, 12, 13, 16, 40, 0)

    base = tmp_path / 'runlog'
    d1 = run_log.create_run_dir(base, now=fixed_now)
    d2 = run_log.create_run_dir(base, now=fixed_now)
    d3 = run_log.create_run_dir(base, now=fixed_now)
    assert d1.name == '20261213_164000'
    assert d2.name == '20261213_164000_2'
    assert d3.name == '20261213_164000_3'

    bad_base = tmp_path / 'not_a_dir'
    bad_base.write_text('x', encoding='utf-8')
    with pytest.raises(RuntimeError, match='log_dir 不是目录'):
        run_log.create_run_dir(bad_base, now=fixed_now)


def test_run_log_writer_buffers_strips_ansi_and_deduplicates(tmp_path):
    run_dir = run_log.create_run_dir(
        tmp_path / 'runlog', now=lambda: datetime(2026, 12, 13, 16, 40, 1))
    ticks = iter([
        datetime(2026, 12, 13, 16, 40, 1, 123000),
        datetime(2026, 12, 13, 16, 40, 1, 456000),
        datetime(2026, 12, 13, 16, 40, 1, 789000),
        datetime(2026, 12, 13, 16, 40, 2, 1000),
    ])
    writer = run_log.RunLogWriter(run_dir, clock=lambda: next(ticks))
    try:
        n1 = Node(package='fastlio2', executable='lio_node')
        n2 = Node(package='fastlio2', executable='lio_node')

        writer.write(ProcessIO(
            text=b'\x1b[32m[INFO] part1 ', fd=1, action=n1,
            name='lio_node-1', cmd=['lio_node'], cwd=None, env={}, pid=1))
        writer.write(ProcessIO(
            text=b'stderr line\r\n', fd=2, action=n1,
            name='lio_node-1', cmd=['lio_node'], cwd=None, env={}, pid=1))
        writer.write(ProcessIO(
            text=b'part2\x1b[0m\nsecond ', fd=1, action=n1,
            name='lio_node-1', cmd=['lio_node'], cwd=None, env={}, pid=1))
        writer.write(ProcessIO(
            text=b'duplicate instance\n', fd=1, action=n2,
            name='lio_node-2', cmd=['lio_node'], cwd=None, env={}, pid=2))
        writer.flush_process(ProcessExited(
            action=n1, returncode=0, name='lio_node-1', cmd=['lio_node'],
            cwd=None, env={}, pid=1))
    finally:
        writer.close()

    assert (run_dir / 'lio_node.log').read_text(encoding='utf-8').splitlines() == [
        'stderr line',
        '[INFO] part1 part2',
        'second ',
    ]
    assert (run_dir / 'lio_node_2.log').read_text(encoding='utf-8').splitlines() == [
        'duplicate instance',
    ]
    assert (run_dir / 'all.log').read_text(encoding='utf-8').splitlines() == [
        '[16:40:01.123] [lio_node] stderr line',
        '[16:40:01.456] [lio_node] [INFO] part1 part2',
        '[16:40:01.789] [lio_node_2] duplicate instance',
        '[16:40:02.001] [lio_node] second ',
    ]


def test_nav_launch_logging_modes_and_event_filtering(tmp_path):
    map_dir = _make_map_dir(tmp_path)
    log_base = tmp_path / 'runlog'

    context, actions = _launch_actions(
        map_dir=str(map_dir), log_dir=str(log_base))
    run_dirs = list(log_base.iterdir())
    assert len(run_dirs) == 1
    run_dir = run_dirs[0]

    first_node_idx = next(
        i for i, a in enumerate(actions)
        if isinstance(a, (Node, IncludeLaunchDescription)))
    io_handler_idx = next(
        i for i, a in enumerate(actions)
        if isinstance(a, RegisterEventHandler)
        and isinstance(a.event_handler, OnProcessIO))
    assert io_handler_idx < first_node_idx

    nodes = [a for a in actions if isinstance(a, Node)]
    assert all(_as_string(n.output, context) == 'screen' for n in nodes)
    pct = next(a for a in actions if isinstance(a, IncludeLaunchDescription))
    assert _as_string(dict(pct.launch_arguments)['output'], context) == 'screen'

    # 模拟节点事件并验证 rviz2 被排除
    lio = next(n for n in nodes if n.node_executable == 'lio_node')
    motion = next(n for n in nodes if n.node_executable == 'motion_plan')
    rviz = next(n for n in nodes if n.node_executable == 'rviz2')

    io_handler = actions[io_handler_idx].event_handler
    for ev in (
        ProcessIO(text=b'lio ready\n', fd=1, action=lio,
                  name='lio_node-1', cmd=['lio_node'], cwd=None, env={}, pid=1),
        ProcessIO(text=b'rviz noise\n', fd=2, action=rviz,
                  name='rviz2-6', cmd=['rviz2'], cwd=None, env={}, pid=6),
        ProcessIO(text=b'plan ok\n', fd=2, action=motion,
                  name='motion_plan-4', cmd=['motion_plan'], cwd=None, env={}, pid=4),
    ):
        if io_handler.matches(ev):
            io_handler.handle(ev, context)

    assert (run_dir / 'lio_node.log').read_text(encoding='utf-8') == 'lio ready\n'
    assert (run_dir / 'motion_plan.log').read_text(encoding='utf-8') == 'plan ok\n'
    assert not (run_dir / 'rviz2.log').exists()
    all_text = (run_dir / 'all.log').read_text(encoding='utf-8')
    assert 'lio ready' in all_text and 'plan ok' in all_text and 'rviz noise' not in all_text

    # log_screen:=false 静默所有节点（含 rviz2 与 pct_planner），保留 LogInfo 摘要
    ctx_silent, actions_silent = _launch_actions(
        map_dir=str(map_dir), log_dir=str(log_base), log_screen='false')
    assert all(n.output == {} for n in actions_silent if isinstance(n, Node))
    pct_silent = next(a for a in actions_silent if isinstance(a, IncludeLaunchDescription))
    assert _as_string(dict(pct_silent.launch_arguments)['output'], ctx_silent) == 'none'
    assert any(isinstance(a, LogInfo) for a in actions_silent)

    # save_log:=false, log_screen:=true 不创建新目录且不注册 OnProcessIO
    before_count = len(list(log_base.iterdir()))
    _, actions_nolog = _launch_actions(
        map_dir=str(map_dir), log_dir=str(log_base), save_log='false')
    assert len(list(log_base.iterdir())) == before_count
    assert not any(
        isinstance(a, RegisterEventHandler) and isinstance(a.event_handler, OnProcessIO)
        for a in actions_nolog)

    # save_log:=false 且 log_screen:=false 按 Fail-Fast 报错
    with pytest.raises(RuntimeError, match='save_log 与 log_screen 不能同时为 false'):
        _launch_actions(
            map_dir=str(map_dir), log_dir=str(log_base),
            save_log='false', log_screen='false')


@pytest.mark.parametrize('log_screen', [True, False])
def test_launch_service_captures_real_and_included_processes(tmp_path, log_screen):
    child_launch = tmp_path / 'child.launch.py'
    child_launch.write_text(
        'from launch import LaunchDescription\n'
        'from launch.actions import ExecuteProcess\n'
        'def generate_launch_description():\n'
        '    return LaunchDescription([\n'
        '        ExecuteProcess(\n'
        '            name="included_worker",\n'
        '            cmd=["' + sys.executable + '", "-c", '
        '"import sys; print(\'inc out\'); print(\'inc err\', file=sys.stderr)"],\n'
        '            output=' + repr(run_log.node_output(log_screen)) + ',\n'
        '        )\n'
        '    ])\n',
        encoding='utf-8',
    )

    run_dir, log_actions, writer = run_log.setup_run_log(
        tmp_path / 'runlog', exclude_executables=('rviz2',))
    try:
        direct_proc = ExecuteProcess(
            name='direct_worker',
            cmd=[sys.executable, '-c',
                 'import sys; print("dir out"); print("dir err", file=sys.stderr)'],
            output=run_log.node_output(log_screen),
        )
        ld = LaunchDescription([
            *log_actions,
            direct_proc,
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(child_launch))),
        ])
        ls = LaunchService(noninteractive=True)
        ls.include_launch_description(ld)
        assert ls.run() == 0
    finally:
        writer.close()

    assert set((run_dir / 'direct_worker.log').read_text(encoding='utf-8').splitlines()) == {
        'dir out', 'dir err',
    }
    assert set((run_dir / 'included_worker.log').read_text(encoding='utf-8').splitlines()) == {
        'inc out', 'inc err',
    }
    all_lines = (run_dir / 'all.log').read_text(encoding='utf-8')
    assert '[direct_worker] dir out' in all_lines
    assert '[direct_worker] dir err' in all_lines
    assert '[included_worker] inc out' in all_lines
    assert '[included_worker] inc err' in all_lines
