import tempfile
import unittest
from pathlib import Path

from tools.data_json_load import get_data_json_list


class ReplayDiscoveryTest(unittest.TestCase):
    def test_nearest_episode_directory_controls_numeric_order(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "episode_2026_export"
            files = []
            for name in ("episode_10", "episode_2", "extra"):
                path = root / name / "data.json"
                path.parent.mkdir(parents=True)
                path.write_text("{}", encoding="utf-8")
                files.append(path)
            (root / "episode_1" / "data.json").mkdir(parents=True)

            discovered = get_data_json_list(root)
            self.assertEqual(discovered, [str(files[1]), str(files[0]), str(files[2])])
            self.assertEqual(get_data_json_list(files[0]), [files[0]])
