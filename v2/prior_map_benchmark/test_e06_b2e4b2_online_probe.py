import unittest
from e06_b2e4b2_online_probe import launch_args
class ArgTest(unittest.TestCase):
 def test_release_argument_discovery(self):
  self.assertEqual(launch_args("Arguments (pass arguments as '<name>:=<value>'):\n    'lidar_topic_name':\n        foo\n    'start_mapping_enabled':\n        bar\n"),{'lidar_topic_name','start_mapping_enabled'})
if __name__=='__main__':unittest.main()
