import json
import tempfile
import unittest
from pathlib import Path
from threading import Thread

from tools.episode_writer import EpisodeWriter


class EpisodeWriterTest(unittest.TestCase):
    def test_close_reports_serialization_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = EpisodeWriter(directory, rerun_log=False)
            writer.create_episode()
            writer.add_item({}, states={"invalid": object()})
            errors = []

            def close():
                try:
                    writer.close()
                except Exception as error:
                    errors.append(error)

            closer = Thread(target=close, daemon=True)
            closer.start()
            closer.join(timeout=5)
            self.assertFalse(closer.is_alive())
            self.assertFalse(writer.worker_thread.is_alive())
            self.assertEqual(len(errors), 1)
            self.assertIsInstance(errors[0].__cause__, TypeError)
            self.assertFalse(Path(writer.json_path).exists())
            with self.assertRaises(RuntimeError):
                writer.create_episode()

    def test_close_drains_pending_records(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = EpisodeWriter(directory, rerun_log=False)
            writer.create_episode()
            for frame in range(3):
                writer.add_item({}, states={"frame": frame})
            writer.close()

            self.assertFalse(writer.worker_thread.is_alive())
            self.assertTrue(writer.is_available)
            saved = json.loads(Path(writer.json_path).read_text(encoding="utf-8"))
            self.assertEqual([row["states"]["frame"] for row in saved["data"]], [0, 1, 2])
