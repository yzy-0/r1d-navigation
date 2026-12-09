import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'command'))
from costmap_guard import STRAIGHT_FRONT_M, STRAIGHT_HALF_WIDTH_M, STRAIGHT_REAR_M


class GlobalCostmapTest(unittest.TestCase):
    def test_global_footprint_matches_r1d_chassis_sweep_geometry(self):
        launch = ET.parse(ROOT / 'command' / 'g1' / 'global.launch')
        config = launch.find(".//rosparam[@ns='global_costmap']")
        parameters = yaml.safe_load(config.text)
        self.assertEqual(parameters.get('footprint'), [
            [-STRAIGHT_REAR_M, -STRAIGHT_HALF_WIDTH_M],
            [STRAIGHT_FRONT_M, -STRAIGHT_HALF_WIDTH_M],
            [STRAIGHT_FRONT_M, STRAIGHT_HALF_WIDTH_M],
            [-STRAIGHT_REAR_M, STRAIGHT_HALF_WIDTH_M],
        ])
        self.assertEqual(parameters.get('footprint_padding'), 0.0)


if __name__ == '__main__':
    unittest.main()
