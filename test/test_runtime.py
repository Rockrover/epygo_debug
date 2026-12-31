"""File selection, read-only playback and layout contracts."""
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import genpy
import rosbag
from sensor_msgs.msg import JointState

from epygo_debug import runtime as ros


class RuntimeTest(unittest.TestCase):
    def test_recording_directory_is_unique_and_empty_bag_is_skipped(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            first = ros.create_folder(root)
            second = ros.create_folder(root)
            self.assertNotEqual(first, second)
            good = first / "data.bag"
            with rosbag.Bag(str(good), "w") as bag:
                bag.write(ros.JOINTS, JointState(), genpy.Time(2))
            with rosbag.Bag(str(second / "data.bag"), "w"):
                pass
            self.assertEqual(ros.message_count(good), 1)
            self.assertEqual(ros.latest_record(root), good)
            good.with_name("data.bag.active").touch()
            self.assertIsNone(ros.latest_record(root))

    def test_layout_topics_match_recorder(self):
        for layout in ("epygo.xml", "control.xml"):
            preset = ET.parse(str(ros.ROOT / "plotjuggler" / layout))
            topics = set(preset.find(".//selected_topics").get("value").split(";"))
            self.assertEqual(topics, set(ros.CHANNELS))
            self.assertEqual(preset.find("previouslyLoaded_Streamer").get("name"), "ROS Topic Subscriber")
            for curve in preset.findall(".//curve"):
                self.assertTrue(any(curve.get("name").startswith(t + "/") for t in topics))

    def test_discovery_filters_wrong_types_and_playback(self):
        with patch.object(ros, "live_uris", return_value=["unused"]), patch.object(ros.rpc, "ServerProxy") as proxy:
            api = proxy.return_value
            api.hasParam.return_value = (1, "", False)
            api.getPublishedTopics.return_value = (1, "", [(ros.JOINTS, "std_msgs/String")])
            self.assertFalse(ros.sessions())
            api.getPublishedTopics.return_value = (1, "", list(ros.CHANNELS.items()))
            self.assertEqual(ros.sessions(), {"unused": ros.CHANNELS})
            api.hasParam.return_value = (1, "", True)
            self.assertFalse(ros.sessions())
