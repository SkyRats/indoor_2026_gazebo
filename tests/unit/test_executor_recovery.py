"""Um take que levanta no rclpy Humble deixa o grupo de callbacks ocupado e a
entidade fora do wait set (executors.py:469-490). O runner desfaz isso."""
import threading
from types import SimpleNamespace as NS

import pytest

pytest.importorskip('rclpy')
from imav_autonomy.runtime import release_after_failed_take


def test_a_failed_take_leaves_nothing_stuck_behind():
    """Run 20260913T064735: tres nos com um take falho, supervisor 2 min vendo
    todos os sensores ausentes, pilha inteira em HOLD."""
    stuck = NS(_executor_event=True)
    fine = NS(_executor_event=False)
    group = NS(_active_entity=stuck, _lock=threading.Lock())
    reentrant = NS()                                   # sem _active_entity: nada a liberar
    node = NS(callback_groups=[group, reentrant], subscriptions=[stuck, fine], timers=[],
              services=[NS(_executor_event=True)], clients=[], guards=[], waitables=[])
    release_after_failed_take(node)
    assert group._active_entity is None
    assert not stuck._executor_event and not node.services[0]._executor_event
    assert not fine._executor_event


def test_both_runners_release_after_a_failed_take():
    from pathlib import Path
    from conftest import ROOT
    for path in ('src/imav_autonomy/imav_autonomy/runtime.py',
                 'src/imav_autonomy/imav_autonomy/perception/rgbd_nodes.py'):
        text = (ROOT/path).read_text()
        assert 'release_after_failed_take(node)' in text, path


def test_the_release_works_on_a_real_humble_node():
    """Run 20260914T021720: `node.callback_groups` nao existe no rclpy Humble e
    o AttributeError derrubou escudo, supervisor e bar_under no failsafe."""
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    rclpy.init()
    try:
        node = Node('recovery_probe')
        sub = node.create_subscription(String, 'probe', lambda m: None, 10)
        sub.callback_group._active_entity = sub
        sub._executor_event = True
        release_after_failed_take(node)
        assert sub.callback_group._active_entity is None
        assert not sub._executor_event
        node.destroy_node()
    finally:
        rclpy.shutdown()
