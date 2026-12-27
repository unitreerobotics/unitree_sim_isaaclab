import runpy
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from pxr import Usd, UsdGeom


class CameraOptionsTests(unittest.TestCase):
    def setUp(self):
        self.stage = Usd.Stage.CreateInMemory()
        self.cameras = [UsdGeom.Camera.Define(self.stage, path)
                        for path in ("/World/front_left", "/World/front_right", "/World/rear")]
        omni = Mock()
        omni.usd.get_context.return_value.get_stage.return_value = self.stage
        with patch.dict(sys.modules, {"omni": omni, "omni.usd": omni.usd}):
            module = runpy.run_path(str(Path(__file__).resolve().parents[1] / "tools/augmentation_utils.py"))
        self.augment = module["batch_augment_cameras_by_name"]

    def test_invalid_list_is_rejected_before_any_camera_changes(self):
        for lengths in ([], [1], (1, 2, 3)):
            with self.subTest(lengths=lengths):
                with self.assertRaisesRegex(ValueError, "focus_distance"):
                    self.augment(["front"], focal_length=15.0, focus_distance=lengths)
                for camera in self.cameras:
                    self.assertFalse(camera.GetFocalLengthAttr().HasAuthoredValueOpinion())

    def test_scalar_and_per_camera_settings(self):
        self.augment(["front"], focal_length=15.0, focus_distance=(3.0, 4.0))
        for index, camera in enumerate(self.cameras[:2]):
            self.assertEqual(camera.GetFocalLengthAttr().Get(), 15.0)
            self.assertEqual(camera.GetFocusDistanceAttr().Get(), 3.0 + index)
        self.assertFalse(self.cameras[2].GetFocalLengthAttr().HasAuthoredValueOpinion())
