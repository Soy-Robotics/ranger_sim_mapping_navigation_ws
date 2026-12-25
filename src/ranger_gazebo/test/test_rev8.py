"""Regression checks for Rev8 data gaps and repeated launch shutdown signals."""
from pathlib import Path
import runpy
import subprocess
import sys
from types import SimpleNamespace

import pytest


@pytest.mark.parametrize("period", [100_000_000, 1_562_500])
def test_stream_checks_every_interval(period):
    monitor = Path(__file__).resolve().parents[3] / 'scripts' / 'monitor_rev8.py'
    stream = runpy.run_path(str(monitor))['Stream']('test', period)
    def send(i):
        sec, ns = divmod(999_000_000 + i * period, 10**9)
        stamp = SimpleNamespace(sec=sec, nanosec=ns)
        stream.record(SimpleNamespace(header=SimpleNamespace(stamp=stamp)))

    for i in range(8):
        send(i)
    assert (stream.count, stream.irregular, stream.missing) == (8, 0, 0)
    send(10)
    send(10)
    send(9)
    assert (stream.irregular, stream.missing) == (3, 2)


def test_duplicate_stop_during_shutdown():
    # Keep signal ownership in a child, never in the pytest runner.
    child = """
import os, signal
import rclpy
from ranger_gazebo.node_lifetime import init_sim_node
spin = init_sim_node()
node = rclpy.create_node('rev8_signal_test')
def stop():
    os.kill(os.getpid(), signal.SIGINT)
    os.kill(os.getpid(), signal.SIGTERM)
node.create_timer(0.05, stop)
node.context.on_shutdown(stop)
spin(node)
stop()
assert not rclpy.ok()
"""
    result = subprocess.run([sys.executable, '-c', child], text=True,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=15)
    assert result.returncode == 0, result.stdout
    assert 'guard condition' not in result.stdout.lower()
    assert '[ERROR]' not in result.stdout
