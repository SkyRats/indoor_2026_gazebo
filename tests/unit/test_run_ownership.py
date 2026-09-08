"""Lifecycle tests use harmless subprocesses with a private run token."""
import importlib.util
import os
import subprocess
import sys
import time
import uuid
from pathlib import Path

from conftest import ROOT

spec=importlib.util.spec_from_file_location('review_cli',ROOT/'tools/imav_cli.py')
cli=importlib.util.module_from_spec(spec)
spec.loader.exec_module(cli)


def test_cuvslam_preflight_requires_visual_slam_and_image_proc(monkeypatch):
    installed = {'isaac_ros_visual_slam'}
    monkeypatch.setattr(
        cli, 'run_text',
        lambda command: '/opt/isaac' if command[-1] in installed else None)
    assert not cli.provider_available('cuvslam')
    installed.add('isaac_ros_image_proc')
    assert cli.provider_available('cuvslam')


def test_run_text_enforces_caller_timeout():
    start = time.monotonic()
    assert cli.run_text(
        [sys.executable, '-c', 'import time; time.sleep(30)'], timeout=0.1) is None
    assert time.monotonic() - start < 2


def test_stop_does_not_touch_an_unrelated_process():
    token=uuid.uuid4().hex
    own=subprocess.Popen([sys.executable,'-c','import time; time.sleep(30)'],
                         env={**os.environ,'IMAV_RUN_TOKEN':token},start_new_session=True)
    other=subprocess.Popen([sys.executable,'-c','import time; time.sleep(30)'])
    try:
        assert cli.stop_owned(token,own.pid,own.poll)
        assert other.poll() is None
        assert cli.owned_processes(token) == []
    finally:
        own.wait(timeout=3)
        other.terminate();other.wait(timeout=3)


def test_silent_launch_still_times_out(tmp_path,monkeypatch):
    real_popen=subprocess.Popen
    def fake_launch(command,**kwargs):
        return real_popen([sys.executable,'-c','import time; time.sleep(30)'],**kwargs)
    monkeypatch.setattr(cli.subprocess,'Popen',fake_launch)
    (tmp_path/'logs').mkdir()
    start=time.monotonic()
    code,_=cli.launch(tmp_path,[],0.2)
    assert code == 124
    assert time.monotonic()-start < 5
    import json
    assert json.loads((tmp_path/'run.json').read_text())['leftover_processes'] == []
