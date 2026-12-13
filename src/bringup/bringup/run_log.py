"""ROS 2 launch 进程日志落盘与终端输出控制。"""

import atexit
from datetime import datetime
from pathlib import Path
import re
import threading

from launch.actions import DeclareLaunchArgument, LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnProcessIO, OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from .launch_utils import enabled, workspace_root

ANSI_ESCAPE_RE = re.compile(r'\x1b\[[0-9;]*[A-Za-z]')


def create_run_dir(base_dir: Path, *, now=None) -> Path:
    """在 base_dir 下原子创建 YYYYMMDD_HHMMSS 时间戳目录；同秒冲突追加 _2/_3...。"""
    base = Path(base_dir)
    if base.exists() and not base.is_dir():
        raise RuntimeError(f'log_dir 不是目录: {base}')
    base.mkdir(parents=True, exist_ok=True)

    stamp = (now or datetime.now)().strftime('%Y%m%d_%H%M%S')
    index = 1
    while True:
        name = stamp if index == 1 else f'{stamp}_{index}'
        candidate = base / name
        try:
            candidate.mkdir(exist_ok=False)
            return candidate
        except FileExistsError:
            index += 1


class RunLogWriter:
    """将各进程 ProcessIO 输出按节点独立落盘，并同步写入带时间戳的 all.log。"""

    def __init__(self, run_dir: Path, *, clock=None):
        self._run_dir = Path(run_dir)
        self._clock = clock or datetime.now
        self._lock = threading.Lock()
        self._all_file = (self._run_dir / 'all.log').open('a', encoding='utf-8')
        self._node_files = {}
        self._labels = {}
        self._label_counts = {}
        self._buffers = {}
        self._closed = False
        atexit.register(self.close)

    def _base_label(self, action, process_name: str, cmd=None) -> str:
        if isinstance(action, Node) and isinstance(action.node_executable, str):
            if action.node_executable:
                return action.node_executable
        stripped = re.sub(r'-\d+$', '', process_name)
        if stripped:
            return stripped
        if cmd:
            return Path(cmd[0]).name
        return 'process'

    def _label_for_locked(self, action, process_name: str, cmd=None) -> str:
        if process_name in self._labels:
            return self._labels[process_name]
        base = self._base_label(action, process_name, cmd)
        count = self._label_counts.get(base, 0) + 1
        self._label_counts[base] = count
        label = base if count == 1 else f'{base}_{count}'
        self._labels[process_name] = label
        return label

    def label_for(self, action, process_name: str, cmd=None) -> str:
        with self._lock:
            return self._label_for_locked(action, process_name, cmd)

    def _node_file_locked(self, label: str):
        handle = self._node_files.get(label)
        if handle is None:
            handle = (self._run_dir / f'{label}.log').open('a', encoding='utf-8')
            self._node_files[label] = handle
        return handle

    def _write_line_locked(self, label: str, line: str) -> None:
        clean = ANSI_ESCAPE_RE.sub('', line)
        ts = self._clock().strftime('%H:%M:%S.%f')[:-3]
        self._node_file_locked(label).write(f'{clean}\n')
        self._all_file.write(f'[{ts}] [{label}] {clean}\n')

    def _flush_label_locked(self, label: str) -> None:
        self._all_file.flush()
        handle = self._node_files.get(label)
        if handle is not None:
            handle.flush()

    def write(self, event) -> None:
        stream = 'stderr' if event.from_stderr else 'stdout'
        text = event.text.decode('utf-8', errors='replace')
        text = text.replace('\r\n', '\n').replace('\r', '\n')
        with self._lock:
            if self._closed:
                return
            key = (event.process_name, stream)
            buf = self._buffers.get(key, '') + text
            parts = buf.split('\n')
            self._buffers[key] = parts[-1]
            if len(parts) > 1:
                label = self._label_for_locked(event.action, event.process_name, event.cmd)
                for line in parts[:-1]:
                    self._write_line_locked(label, line)
                self._flush_label_locked(label)

    def flush_process(self, event) -> None:
        with self._lock:
            if self._closed:
                return
            label = None
            for stream in ('stdout', 'stderr'):
                rem = self._buffers.pop((event.process_name, stream), '')
                if rem:
                    if label is None:
                        label = self._label_for_locked(
                            event.action, event.process_name, event.cmd)
                    self._write_line_locked(label, rem)
            if label is not None:
                self._flush_label_locked(label)

    def flush_all(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._all_file.flush()
            for handle in self._node_files.values():
                handle.flush()

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            for (process_name, _), rem in list(self._buffers.items()):
                if rem:
                    label = self._labels.get(process_name) or re.sub(r'-\d+$', '', process_name)
                    self._write_line_locked(label or 'process', rem)
            self._buffers.clear()
            self._all_file.flush()
            self._all_file.close()
            for handle in self._node_files.values():
                handle.flush()
                handle.close()
            self._node_files.clear()
            self._closed = True
        atexit.unregister(self.close)


def arguments():
    return [
        DeclareLaunchArgument(
            'save_log', default_value='true',
            description='是否将导航节点日志写入 runlog/<YYYYMMDD_HHMMSS>/'),
        DeclareLaunchArgument(
            'log_screen', default_value='true',
            description='是否在终端打印节点日志（false 时仅写文件并静默终端节点输出）'),
        DeclareLaunchArgument(
            'log_dir', default_value='',
            description='日志根目录（默认工作空间根目录下的 runlog/）'),
    ]


def resolve_log_options(context):
    """校验并解析日志开关与根目录。"""
    save_log = enabled(context, 'save_log')
    log_screen = enabled(context, 'log_screen')
    if not save_log and not log_screen:
        raise RuntimeError(
            'save_log 与 log_screen 不能同时为 false，否则节点日志既不落盘也不输出到终端')
    if not save_log:
        return save_log, log_screen, None
    raw = LaunchConfiguration('log_dir').perform(context).strip()
    base_dir = Path(raw).expanduser().absolute() if raw else workspace_root() / 'runlog'
    return save_log, log_screen, base_dir


def node_output(log_screen: bool):
    """返回传给 launch_ros Node(output=...) 的配置；空字典可静默 stdout 与 stderr。"""
    return 'screen' if log_screen else {}


def setup_run_log(base_dir: Path, *, exclude_executables=(), now=None, clock=None):
    """创建本次运行日志目录并返回需注册到 LaunchDescription 前部的事件处理器列表。"""
    run_dir = create_run_dir(base_dir, now=now)
    writer = RunLogWriter(run_dir, clock=clock)
    excluded = set(exclude_executables)

    def _matches(action) -> bool:
        if isinstance(action, Node) and isinstance(action.node_executable, str):
            return action.node_executable not in excluded
        return True

    actions = [
        LogInfo(msg=f'节点日志目录：{run_dir}'),
        RegisterEventHandler(OnProcessIO(
            target_action=_matches,
            on_stdout=writer.write,
            on_stderr=writer.write,
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=_matches,
            on_exit=lambda event, _: writer.flush_process(event),
        )),
        RegisterEventHandler(OnShutdown(
            on_shutdown=lambda event, _: writer.flush_all(),
        )),
    ]
    return run_dir, actions, writer
