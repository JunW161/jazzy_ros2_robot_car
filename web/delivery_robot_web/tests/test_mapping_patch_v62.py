"""No-ROS mapping regression tests. Never publishes motor commands."""
from collections import deque
import queue
import sys
import threading
import time
from types import ModuleType, SimpleNamespace as NS
from pathlib import Path

from delivery_robot_web.core import DEFAULT_CONFIG, MotionLease
from delivery_robot_web.ros_adapter import RosAdapter


def scan(t):
    return NS(header=NS(stamp=NS(sec=int(t), nanosec=int((t-int(t))*1e9)), frame_id='base_laser'))


def sample():
    r = RosAdapter.__new__(RosAdapter)
    r.lock=threading.RLock()
    r.config=DEFAULT_CONFIG.copy()
    r.map_capture_enabled=False
    r.map_msg=None; r.map_at=0.0; r.map_rev=0
    r.cached={'tf_map':None,'scan_points':[]}
    r.pending_scans=deque(); r.scan_history=deque(maxlen=10)
    r.arrivals={'odom':deque(maxlen=50),'scan':deque(maxlen=50)}
    r.gate_forwarded=r.gate_dropped=0
    r.gate_expired=r.gate_out_of_order=r.gate_invalid=0
    r.gate_last_scan_stamp=0.0
    return r


def test_no_replay_from_prior_session():
    r=sample()
    r.on_scan(scan(101.0))
    assert not r.pending_scans
    r.begin_map_session()
    r.on_scan(scan(102.0))
    assert len(r.pending_scans)==1
    r.end_map_session()
    assert not r.pending_scans
    r.on_scan(scan(103.0))
    assert not r.pending_scans
    r.begin_map_session()
    assert not r.pending_scans and r.gate_forwarded==0 and r.gate_dropped==0


def test_reject_duplicate_old_and_invalid_stamps():
    r=sample();r.begin_map_session()
    for t in (200,201,201,200,0,202): r.on_scan(scan(t))
    assert [p.header.stamp.sec for _,p in r.pending_scans]==[200,201,202]
    assert r.gate_out_of_order==2 and r.gate_invalid==1 and r.gate_dropped==3


def test_backlog_is_bounded_and_counted():
    r=sample();r.begin_map_session()
    for t in range(100,120):r.on_scan(scan(t))
    assert len(r.pending_scans)==8
    assert [p.header.stamp.sec for _,p in r.pending_scans]==list(range(112,120))
    assert r.gate_dropped==12 and r.gate_expired==12


def test_stale_scan_removed_and_fresh_stamp_unchanged(monkeypatch):
    r=sample();r.begin_map_session()
    r.motion=MotionLease(r.config)
    r.status=lambda: {}
    r.motion_ready=lambda _s: True
    r.jobs=queue.Queue()
    r.last_stop=0;r.zeros_remaining=0;r.was_armed=False;r.cmd_pub=None
    r.last_graph=r.last_service=time.monotonic()+100
    old=scan(100); fresh=scan(101)
    r.pending_scans=deque([(time.monotonic()-1,old),(time.monotonic(),fresh)])
    r.lookup=lambda *args: object()
    published=[];r.gate_pub=NS(publish=published.append)
    mod=ModuleType('rclpy.time');mod.Time=NS(from_msg=lambda stamp:stamp)
    monkeypatch.setitem(sys.modules,'rclpy.time',mod)
    r.tick()
    assert published==[fresh] and published[0].header.stamp.sec==101
    assert r.gate_expired==1 and r.gate_forwarded==1 and r.gate_dropped==1


def test_web_displays_real_mapping_mode_and_counters():
    statics=Path(__file__).resolve().parents[1]/'delivery_robot_web'/'static'
    html=(statics/'index.html').read_text()
    js=(statics/'app.js').read_text()
    assert 'id="mappingScanHealth"' in html
    assert "let liveMapMode = 'technical'" in js
    assert "gate.out_of_order" in js and "gate.expired" in js
    assert "id==='straightRpm'&&choices.includes(20)" in js
