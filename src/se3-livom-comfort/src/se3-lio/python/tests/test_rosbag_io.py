"""Exercise both bag consumers against real ROS 1 and ROS 2 recordings."""
import importlib.util
from pathlib import Path

import pytest
from rosbags.rosbag1 import Writer as Writer1
from rosbags.rosbag2 import Writer as Writer2
from rosbags.typesys import Stores, get_typestore

from se3_lio.datasets.comfort_bag import _bag, _messages

spec = importlib.util.spec_from_file_location('se3_extract', Path(__file__).resolve().parents[4] / 'tools/extract.py')
extract = importlib.util.module_from_spec(spec)
spec.loader.exec_module(extract)


@pytest.mark.parametrize('ros2', [False, True])
def test_readers_preserve_selected_messages(tmp_path, ros2):
    store = get_typestore(Stores.ROS2_HUMBLE if ros2 else Stores.ROS1_NOETIC)
    name = 'std_msgs/msg/String'
    path = tmp_path / ('mission_imu' if ros2 else 'mission_imu.bag')
    writer = Writer2(path, version=9) if ros2 else Writer1(path)
    with writer:
        selected = writer.add_connection('/imu', name, typestore=store)
        other = writer.add_connection('/other', name, typestore=store)
        serialize = store.serialize_cdr if ros2 else store.serialize_ros1
        for i, connection in enumerate([selected, other, selected]):
            writer.write(connection, i + 1, serialize(store.types[name](data=str(i)), name))
    for reader in [_messages, extract.messages]:
        assert [(topic, msg.data) for topic, msg in reader(str(path), ['/imu'])] == [('/imu', '0'), ('/imu', '2')]
    for find in [_bag, extract.bag]:
        assert Path(find(str(tmp_path), 'imu')) == path
        if ros2:
            assert Path(find(str(path), 'hesai')) == path


def test_ambiguous_bags_fail(tmp_path):
    (tmp_path / 'a_imu.bag').touch()
    (tmp_path / 'b_imu.bag').touch()
    for find in [_bag, extract.bag]:
        with pytest.raises(FileNotFoundError):
            find(str(tmp_path), 'imu')
