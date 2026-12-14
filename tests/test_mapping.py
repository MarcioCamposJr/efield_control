import numpy as np
import pytest

from efield_control.configuration import CircularMappingConfig
from efield_control.field_processing import project_hemisphere
from efield_control.mapping import circular_serpentine, planar_serpentine, projected_disk


def test_planar_path_is_serpentine() -> None:
    points = list(planar_serpentine([-1, 0, 1], [10, 20]))
    assert [(point.dx_mm, point.dy_mm) for point in points] == [
        (-1, 10),
        (0, 10),
        (1, 10),
        (1, 20),
        (0, 20),
        (-1, 20),
    ]


def test_circular_path_is_serpentine() -> None:
    points = list(circular_serpentine([0, 90, 180], [30, 60]))
    assert [(point.base_deg, point.inclination_deg) for point in points] == [
        (0, 30),
        (90, 30),
        (180, 30),
        (180, 60),
        (90, 60),
        (0, 60),
    ]


def test_projected_disk_has_uniform_xy_spacing_and_round_trips_to_the_shell():
    grid = CircularMappingConfig(projected_radius_mm=41.1, spacing_mm=2.48)
    points = list(projected_disk(grid, 75))
    xyz = np.array([(p.x_mm, p.y_mm, p.z_mm) for p in points])
    angles = np.array([p.motor_angles for p in points])
    assert len(points) == 1003
    assert np.count_nonzero(np.linalg.norm(xyz[:, :2], axis=1) == 0) == 1
    assert np.linalg.norm(xyz[:, :2], axis=1).max() <= 41.1
    np.testing.assert_allclose(np.linalg.norm(xyz, axis=1), 75)
    np.testing.assert_allclose(np.array(project_hemisphere(*angles.T)).T * 75, xyz[:, :2], atol=1e-12)
    assert np.max(abs(np.diff(angles[:, 0]))) < 90
    x, y = xyz[:, :2].T
    distances = np.hypot(x[:, None] - x, y[:, None] - y)
    np.fill_diagonal(distances, np.inf)
    np.testing.assert_allclose(distances.min(axis=1), 2.48)


@pytest.mark.parametrize("options", [
    dict(projected_radius_mm=10), dict(spacing_mm=2), dict(radial_axis="base"),
    dict(projected_radius_mm=10, spacing_mm=0), dict(projected_radius_mm=10, spacing_mm=11),
    dict(projected_radius_mm=10, spacing_mm=True), dict(projected_radius_mm=float("nan"), spacing_mm=1),
    dict(projected_radius_mm=10, spacing_mm=2, radial_axis="x"),
])
def test_invalid_disk_settings(options):
    with pytest.raises(ValueError):
        CircularMappingConfig(**options)


def test_disk_must_fit_the_shell_and_point_budget():
    with pytest.raises(ValueError, match="radius"):
        list(projected_disk(CircularMappingConfig(projected_radius_mm=76, spacing_mm=1), 75))
    with pytest.raises(ValueError, match="100,000"):
        list(projected_disk(CircularMappingConfig(projected_radius_mm=30, spacing_mm=0.01), 75))

