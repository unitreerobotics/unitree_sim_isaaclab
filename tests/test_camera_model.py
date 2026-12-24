import numpy as np

from launcher.camera_model import distort, undistort


K = [[300.0, 0.0, 320.0], [0.0, 280.0, 240.0], [0.0, 0.0, 1.0]]


def test_zero_coefficient_fisheye_uses_angle_projection():
    view = {"K": K, "distortion": {"model": "fisheye"}}
    # At 45 degrees the normalized fisheye radius is pi/4, but the pinhole radius is 1.
    pixels = [[320.0, 240.0], [320.0 + 300.0 * np.pi / 4, 240.0]]
    ideal = [[320.0, 240.0], [620.0, 240.0]]
    np.testing.assert_allclose(undistort(view, pixels), ideal)


def test_fisheye_round_trip_off_axis():
    view = {"K": K, "distortion": {"model": "fisheye", "k1": 0.0, "k2": 0.0}}
    ideal = [[20.0, -40.0], [560.0, 310.0], [1820.0, 240.0]]
    np.testing.assert_allclose(undistort(view, distort(view, ideal)), ideal)


def test_fisheye_outside_forward_hemisphere():
    view = {"K": K, "distortion": {"model": "fisheye"}}
    pixels = [[820.0, 240.0], [320.0, -300.0]]
    np.testing.assert_array_equal(undistort(view, pixels), pixels)


def test_zero_coefficient_pinhole_is_unchanged():
    pixels = [[100.0, 100.0], [320.0, 240.0]]
    np.testing.assert_array_equal(undistort({"K": K}, pixels), pixels)
