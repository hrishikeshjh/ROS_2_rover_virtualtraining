"""Unit tests for natural-language semantic room parser."""

from pathlib import Path
import sys
import unittest
import yaml

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rover_mission.semantic_nav_core import parse_semantic_command  # noqa: E402


class TestSemanticNav(unittest.TestCase):
    def setUp(self):
        cfg = yaml.safe_load((_PKG_ROOT / 'config' / 'semantic_rooms.yaml').read_text(encoding='utf-8'))
        self.locations = cfg['locations']

    def test_ordered_multi_room_command(self):
        self.assertEqual(
            parse_semantic_command('check the kitchen and office, then return to the charging dock', self.locations),
            ['kitchen', 'study', 'dock'],
        )

    def test_alias_and_unknown(self):
        self.assertEqual(parse_semantic_command('go look at the espresso machine', self.locations), ['kitchen'])
        self.assertEqual(parse_semantic_command('fly to mars', self.locations), [])

    def test_warehouse_rooms_config(self):
        wh = yaml.safe_load((_PKG_ROOT / 'config' / 'warehouse_rooms.yaml').read_text(encoding='utf-8'))
        locs = wh['locations']
        self.assertEqual(
            parse_semantic_command('go to the west aisle then the loading bay and return to dock', locs),
            ['west_aisle', 'east_loading_bay', 'dock'],
        )
        for key, meta in locs.items():
            self.assertIn('x', meta, key)
            self.assertIn('y', meta, key)
            self.assertTrue(meta.get('aliases'), key)


if __name__ == '__main__':
    unittest.main()
