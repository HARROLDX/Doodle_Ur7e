from types import SimpleNamespace
import numpy as np
import pytest
import yaml
pytest.importorskip('rclpy')
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Image, CameraInfo
from doodle_ur7e.core import load_config
from doodle_ur7e.ros import Robot
from pathlib import Path
import doodle_ur7e.ros as adapter


def test_calibration_skips_frame_older_than_tf_buffer(monkeypatch, tmp_path):
    node = SimpleNamespace(c=load_config(Path(__file__).resolve().parents[1]/'config/lab.yaml'), image=None)
    observed = []
    counter = 0
    def spin(_node, timeout_sec):
        nonlocal counter
        counter += 1
        msg = Image()
        msg.header.stamp.sec = counter
        msg.header.frame_id = 'camera_color_optical_frame'
        node.image = msg
    def available(base, frame, stamp, return_debug_tuple):
        assert return_debug_tuple is True
        return (stamp.nanoseconds >= 2*10**9, 'frame predates earliest transform')
    def lookup(base, frame, stamp):
        observed.append(stamp.nanoseconds)
        t = TransformStamped()
        t.transform.rotation.w = 1.
        return t
    info = CameraInfo()
    info.k = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
    node.capture = lambda: (np.zeros((2, 2, 3), dtype=np.uint8), node.image, info)
    node.buffer = SimpleNamespace(can_transform=available, lookup_transform=lookup)
    monkeypatch.setattr(adapter.rclpy, 'spin_once', spin)
    monkeypatch.setattr(adapter, 'estimate', lambda *args: (np.eye(4), .5))
    out = tmp_path/'paper.yaml'
    Robot.calibrate(node, str(out))
    result = yaml.safe_load(out.read_text())
    assert counter == 13
    assert observed == [i*10**9 for i in range(2, 14)]
    assert result['verified'] is False
    assert result['reprojection_rms_px'] == .5
