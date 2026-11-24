"""Shared helpers for the robinlab_go2 launch files (not a launch file itself).

A launch file here is a CHAIN of steps. Each step has:
  main  : the process to start (a Node or an ExecuteProcess)
  gate  : a short bash check that exits 0 when that step is REALLY ready
          (a topic delivers messages, a TF exists, a node is listed)

Rules applied by chain():
  1. Step i+1 is started only after the gate of step i exits 0 (never on a fixed sleep).
  2. If a gate fails (timeout) and the step is critical -> shut the whole launch down,
     so later steps are never started on top of a broken one.
  3. If a critical process dies AFTER it was running ('watch') -> shut the whole launch down,
     so nothing keeps running on top of a dead dependency (e.g. FAST-LIO without the Livox).
"""
import os
import shlex

from launch.actions import (ExecuteProcess, LogInfo, RegisterEventHandler,
                            SetEnvironmentVariable, Shutdown, TimerAction)
from launch.event_handlers import OnProcessExit, OnProcessStart

CYCLONE_XML = '/root/robinlab_ws/robot-env/cyclonedds.xml'


def dds_env():
    """`docker exec` does not inherit what the entrypoint exported: set CycloneDDS here if missing."""
    if not os.environ.get('CYCLONEDDS_URI') and os.path.exists(CYCLONE_XML):
        return [SetEnvironmentVariable('CYCLONEDDS_URI', 'file://' + CYCLONE_XML)]
    return []


# --- gate checks: each returns a bash snippet that exits 0 when ready, 1 on timeout -----------------

def topic_has_data(topic, timeout):
    # `ros2 topic echo` exits at once if the topic does not exist yet, so retry until the deadline.
    # sensor_data QoS (best effort) matches both reliable and best-effort publishers.
    # --no-arr avoids printing big arrays (point clouds, images).
    t = shlex.quote(topic)
    return (f'end=$((SECONDS+{int(timeout)})); while [ $SECONDS -lt $end ]; do '
            f'timeout 5 ros2 topic echo --once --no-arr --qos-profile sensor_data {t} '
            f'>/dev/null 2>&1 && exit 0; sleep 1; done; echo "gate: no data on {topic}" >&2; exit 1')


def topic_exists(topic, timeout):
    # Weaker check: someone advertises the topic (used when data may legitimately not flow yet).
    t = shlex.quote(topic)
    return (f'for i in $(seq 1 {int(timeout)}); do ros2 topic list 2>/dev/null | grep -qx {t} && exit 0; '
            f'sleep 1; done; echo "gate: topic {topic} not advertised" >&2; exit 1')


def tf_exists(parent, child, timeout):
    return (f'timeout {int(timeout)} ros2 run tf2_ros tf2_echo {shlex.quote(parent)} {shlex.quote(child)} '
            f'2>/dev/null | grep -m1 -q "At time" || {{ echo "gate: no TF {parent}->{child}" >&2; exit 1; }}')


def node_exists(node, timeout):
    n = shlex.quote(node)
    return (f'for i in $(seq 1 {int(timeout)}); do ros2 node list 2>/dev/null | grep -qx {n} && exit 0; '
            f'sleep 1; done; echo "gate: node {node} not found" >&2; exit 1')


def gate(*checks):
    """All checks must pass, in order."""
    script = ' && '.join(f'( {c} )' for c in checks)
    return ExecuteProcess(cmd=['bash', '-c', script], name='gate', output='screen')


# --- the chain --------------------------------------------------------------------------------------

def chain(tag, steps, settle=1.0, done_msg='ready'):
    """steps: list of dict(name, main, gate, critical=True, watch=True). Returns launch actions."""
    settle = max(float(settle), 0.1)
    out = []

    def start(i):
        return [LogInfo(msg=f'[{tag}] starting: {steps[i]["name"]}'), steps[i]['main']]

    def on_gate_exit(i):
        def handler(event, context):
            s = steps[i]
            if event.returncode == 0:
                msgs = [LogInfo(msg=f'[{tag}] OK: {s["name"]}')]
                if i + 1 < len(steps):
                    return msgs + [TimerAction(period=settle, actions=start(i + 1))]
                return msgs + [LogInfo(msg=f'[{tag}] {done_msg}')]
            if s.get('critical', True):
                return [LogInfo(msg=f'[{tag}] ERROR: {s["name"]} not ready (gate rc={event.returncode}). '
                                    'Shutting down; later steps are NOT started.'),
                        Shutdown(reason=f'{s["name"]} not ready')]
            msgs = [LogInfo(msg=f'[{tag}] WARNING: {s["name"]} not ready; continuing without it.')]
            if i + 1 < len(steps):
                return msgs + [TimerAction(period=settle, actions=start(i + 1))]
            return msgs
        return handler

    def on_main_exit(i):
        def handler(event, context):
            if context.is_shutdown:          # normal Ctrl+C: nothing to report
                return None
            s = steps[i]
            if s.get('critical', True):
                return [LogInfo(msg=f'[{tag}] ERROR: {s["name"]} exited (rc={event.returncode}). '
                                    'Shutting down everything that depends on it.'),
                        Shutdown(reason=f'{s["name"]} exited')]
            return [LogInfo(msg=f'[{tag}] WARNING: {s["name"]} exited (rc={event.returncode}).')]
        return handler

    for i, s in enumerate(steps):
        out.append(RegisterEventHandler(OnProcessStart(target_action=s['main'], on_start=[s['gate']])))
        out.append(RegisterEventHandler(OnProcessExit(target_action=s['gate'], on_exit=on_gate_exit(i))))
        if s.get('watch', True):
            out.append(RegisterEventHandler(OnProcessExit(target_action=s['main'], on_exit=on_main_exit(i))))
    return out + start(0)
