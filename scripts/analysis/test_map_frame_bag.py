"""make_map_frame_bag.py and verify_map_frame_bag.py on a small synthetic bag.

Needs a sourced ROS 2 environment.
"""
import math
import os
import sys

import numpy as np
import pytest

rosbag2_py = pytest.importorskip('rosbag2_py')
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.serialization import serialize_message  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import make_map_frame_bag as mk  # noqa: E402
import verify_map_frame_bag as vf  # noqa: E402

NS = 'car'
T0 = 1_766_000_000_123_456_789      # large enough that float seconds lose nanoseconds
MS = 1_000_000
TYPES = {'tf': 'tf2_msgs/msg/TFMessage', 'pose_map': 'nav_msgs/msg/Odometry',
         'odometry/local': 'nav_msgs/msg/Odometry',
         'amcl_pose': 'geometry_msgs/msg/PoseWithCovarianceStamped'}
AMCL_COV = np.array([[0.04, 0.01, 0.002], [0.01, 0.09, 0.003], [0.002, 0.003, 0.02]])


def set_stamp(h, ns):
    h.stamp.sec, h.stamp.nanosec = int(ns // 10**9), int(ns % 10**9)


def set_yaw(q, yaw):
    q.z, q.w = math.sin(yaw / 2), math.cos(yaw / 2)


def write(path, rows):
    """rows: (topic, msg, receive time)."""
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('', ''))
    for topic in sorted({r[0] for r in rows}):
        w.create_topic(rosbag2_py.TopicMetadata(name=f'/{NS}/{topic}', type=TYPES[topic],
                                                serialization_format='cdr'))
    for topic, msg, t in rows:
        w.write(f'/{NS}/{topic}', serialize_message(msg), int(t))
    del w


def tf_msg(ns, x, y, yaw):
    tr = TransformStamped()
    set_stamp(tr.header, ns)
    tr.header.frame_id, tr.child_frame_id = 'map', 'odom'
    tr.transform.translation.x, tr.transform.translation.y = x, y
    set_yaw(tr.transform.rotation, yaw)
    return TFMessage(transforms=[tr])


def odom_msg(ns, i):
    m = Odometry()
    set_stamp(m.header, ns)
    m.pose.pose.position.x, m.pose.pose.position.y = 0.01 * i, 0.002 * i
    set_yaw(m.pose.pose.orientation, 3.0 + 0.01 * i)    # crosses +-180 deg
    cov = np.zeros((6, 6))
    cov[np.diag_indices(6)] = [0.5, 0.1, 0.7, 0.8, 0.9, 0.05]
    m.pose.covariance = cov.ravel().tolist()
    return m


@pytest.fixture
def bags(tmp_path):
    """100 odometry messages at 50 Hz; map->odom from message 20 to message 80, 0.1 s apart."""
    stamps = [T0 + 20 * MS * i for i in range(100)]
    write(tmp_path / 'src', [('odometry/local', odom_msg(s, i), s + 3 * MS)
                             for i, s in enumerate(stamps)])
    loc = [('tf', tf_msg(stamps[i], 0.3, -0.2, 1.2 + 0.001 * i), stamps[i])
           for i in range(20, 81, 5)]
    amcl = PoseWithCovarianceStamped()
    set_stamp(amcl.header, stamps[50])
    cov = np.zeros((6, 6))
    cov[np.ix_((0, 1, 5), (0, 1, 5))] = AMCL_COV
    amcl.pose.covariance = cov.ravel().tolist()
    write(tmp_path / 'loc', loc + [('amcl_pose', amcl, stamps[50])])
    return tmp_path, stamps


def make(tmp, monkeypatch):
    monkeypatch.setattr(sys, 'argv', ['make', '--source', str(tmp / 'src'), '--localization',
                                      str(tmp / 'loc'), '--out', str(tmp / 'out'), '--ns', NS,
                                      '--storage', 'sqlite3'])
    mk.main()


def verify(tmp, monkeypatch, name='out'):
    monkeypatch.setattr(sys, 'argv', ['verify', '--source', str(tmp / 'src'), '--derived',
                                      str(tmp / name), '--ns', NS])
    return vf.main()


def rewrite(tmp, change):
    """Copy out -> bad, passing every message through change(topic, msg) (None drops it)."""
    rows = []
    for topic, m, t in vf.read(str(tmp / 'out'), [f'/{NS}/tf', f'/{NS}/pose_map']):
        short = topic[len(NS) + 2:]
        m = change(short, m)
        if m is not None:
            rows.append((short, m, t))
    write(tmp / 'bad', rows)


def test_export_covers_the_localizer_span_and_verifies(bags, monkeypatch, capsys):
    tmp, stamps = bags
    make(tmp, monkeypatch)
    der = [m for _, m, _ in vf.read(str(tmp / 'out'), [f'/{NS}/pose_map'])]
    assert [m.header.stamp.sec * 10**9 + m.header.stamp.nanosec for m in der] == stamps[20:81]
    readme = (tmp / 'out.README.md').read_text()
    assert '50.0 Hz' in readme and '39 source messages before' in readme
    # before AMCL's fix: the source block rotated by map->odom; after it: AMCL's whole block
    first, last = (np.reshape(m.pose.covariance, (6, 6)) for m in (der[0], der[-1]))
    c, s = math.cos(1.22), math.sin(1.22)
    rot = np.array([[c, -s], [s, c]])
    np.testing.assert_allclose(first[:2, :2], rot @ np.diag([0.5, 0.1]) @ rot.T, atol=1e-12)
    np.testing.assert_allclose(last[np.ix_((0, 1, 5), (0, 1, 5))], AMCL_COV)
    np.testing.assert_allclose(np.diag(last)[2:5], [0.7, 0.8, 0.9])
    capsys.readouterr()
    assert verify(tmp, monkeypatch) == 0
    assert 'VERDICT: PASS' in capsys.readouterr().out


def bad_yaw(topic, m):
    if topic == 'pose_map':
        q = m.pose.pose.orientation
        set_yaw(q, mk.yaw_of(q) + 0.01)
    return m


def bad_covariance(topic, m):
    if topic == 'pose_map':
        c = np.array(m.pose.covariance)
        c[1] = c[6] = 5.0
        m.pose.covariance = c.tolist()
    return m


def no_transform(topic, m):
    return m if topic == 'pose_map' else None


@pytest.mark.parametrize('change, says', [
    (bad_yaw, '0.5730 deg'), (bad_covariance, '61 pose_map covariances are not valid'),
    (no_transform, 'no map->odom')])
def test_verifier_rejects(bags, monkeypatch, capsys, change, says):
    tmp, _ = bags
    make(tmp, monkeypatch)
    rewrite(tmp, change)
    capsys.readouterr()
    assert verify(tmp, monkeypatch, 'bad') == 1
    out = capsys.readouterr().out
    assert says in out and 'VERDICT: FAIL' in out


def test_verifier_rejects_a_missing_message(bags, monkeypatch, capsys):
    tmp, stamps = bags
    make(tmp, monkeypatch)
    gone = stamps[40]
    rewrite(tmp, lambda topic, m: None if topic == 'pose_map' and
            m.header.stamp.sec * 10**9 + m.header.stamp.nanosec == gone else m)
    capsys.readouterr()
    assert verify(tmp, monkeypatch, 'bad') == 1
    assert 'counts 61 vs 60' in capsys.readouterr().out


def test_no_overlap_is_refused(bags, monkeypatch):
    tmp, stamps = bags
    write(tmp / 'late', [('tf', tf_msg(stamps[-1] + 10**9, 0.0, 0.0, 0.0), stamps[-1] + 10**9)])
    monkeypatch.setattr(sys, 'argv', ['make', '--source', str(tmp / 'src'), '--localization',
                                      str(tmp / 'late'), '--out', str(tmp / 'o2'), '--ns', NS,
                                      '--storage', 'sqlite3'])
    with pytest.raises(SystemExit, match='inside the map->odom span'):
        mk.main()
