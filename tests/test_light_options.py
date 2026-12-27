import runpy
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from pxr import Usd, UsdGeom, UsdLux


class LightOptionsTests(unittest.TestCase):
    def setUp(self):
        self.stage = Usd.Stage.CreateInMemory()
        omni = Mock()
        omni.usd.get_context.return_value.get_stage.return_value = self.stage
        with patch.dict(sys.modules, {"omni": omni, "omni.usd": omni.usd}):
            module = runpy.run_path(str(Path(__file__).resolve().parents[1] / "tools/augmentation_utils.py"))
        self.update = module["update_light"]

    def test_launcher_options_and_repeated_updates(self):
        for kind in (UsdLux.DomeLight, UsdLux.DistantLight, UsdLux.SphereLight, UsdLux.RectLight):
            with self.subTest(kind=kind):
                path = "/World/" + kind.__name__
                light = kind.Define(self.stage, path)
                for value in (False, True):
                    self.update(path, color=(0.75, 0.75, 0.75), intensity=500.0,
                                radius=0.1, enabled=value, cast_shadows=value)
                    visibility = UsdGeom.Tokens.inherited if value else UsdGeom.Tokens.invisible
                    self.assertEqual(light.GetVisibilityAttr().Get(), visibility)
                    self.assertEqual(UsdLux.ShadowAPI(light.GetPrim()).GetShadowEnableAttr().Get(), value)
                    self.assertEqual(light.GetIntensityAttr().Get(), 500.0)

    def test_temperature_and_omitted_values(self):
        light = UsdLux.SphereLight.Define(self.stage, "/World/light")
        self.update("/World/light", temperature=3500.0)
        self.assertTrue(light.GetEnableColorTemperatureAttr().Get())
        self.assertEqual(light.GetColorTemperatureAttr().Get(), 3500.0)
        self.update("/World/light")
        self.assertEqual(light.GetColorTemperatureAttr().Get(), 3500.0)
        self.assertFalse(light.GetVisibilityAttr().HasAuthoredValueOpinion())
        self.assertFalse(light.GetPrim().HasAPI(UsdLux.ShadowAPI))
