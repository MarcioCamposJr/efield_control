"""Generate serpentine paths and measure the sensor at each position."""

from __future__ import annotations

from dataclasses import dataclass
from math import asin, atan, ceil, degrees, hypot, isclose, sqrt
from typing import Iterable, Iterator

from .acquisition import AcquisitionService
from .configuration import CircularMappingConfig
from .domain import Measurement, Pose
from .ports import AngularPositioner, CartesianRobot


@dataclass(frozen=True, slots=True)
class PlanarPoint:
    row: int
    column: int
    dx_mm: float
    dy_mm: float


@dataclass(frozen=True, slots=True)
class AngularPoint:
    row: int
    column: int
    base_deg: float
    inclination_deg: float
    x_mm: float | None = None
    y_mm: float | None = None
    z_mm: float | None = None
    swap_axes: bool = False

    @property
    def motor_angles(self) -> tuple[float, float]:
        # Keep the saved azimuth and signed tilt independent of the motor wiring.
        if self.swap_axes:
            return self.inclination_deg, self.base_deg
        return self.base_deg, self.inclination_deg


def planar_serpentine(
    x_offsets_mm: Iterable[float], y_offsets_mm: Iterable[float]
) -> Iterator[PlanarPoint]:
    """Generate X/Y offsets in mm, alternating the X direction between rows."""
    xs = tuple(float(value) for value in x_offsets_mm)
    ys = tuple(float(value) for value in y_offsets_mm)
    if not xs or not ys:
        raise ValueError("A planar map requires both X and Y values.")

    for row, y_mm in enumerate(ys):
        columns = range(len(xs)) if row % 2 == 0 else range(len(xs) - 1, -1, -1)
        for column in columns:
            yield PlanarPoint(row, column, xs[column], y_mm)


def circular_serpentine(
    base_angles_deg: Iterable[float], inclination_angles_deg: Iterable[float]
) -> Iterator[AngularPoint]:
    """Generate absolute logical base/inclination angles in degrees."""
    bases = tuple(float(value) for value in base_angles_deg)
    inclinations = tuple(float(value) for value in inclination_angles_deg)
    if not bases or not inclinations:
        raise ValueError("A circular map requires both angle sets.")

    for row, inclination in enumerate(inclinations):
        columns = (
            range(len(bases)) if row % 2 == 0 else range(len(bases) - 1, -1, -1)
        )
        for column in columns:
            yield AngularPoint(row, column, bases[column], inclination)


def projected_disk(grid: CircularMappingConfig, shell_radius_mm: float) -> Iterator[AngularPoint]:
    """Scan a triangular XY lattice on the upper hemisphere, alternating along Y."""
    radius, spacing = grid.projected_radius_mm, grid.spacing_mm
    if radius is None or spacing is None or not 0 < radius <= shell_radius_mm:
        raise ValueError("projected_radius_mm must be positive and within the physical shell radius.")
    if radius / spacing > sqrt(100_000):
        raise ValueError("The projected disk exceeds 100,000 points.")
    extent = ceil(2 * (radius / spacing) / sqrt(3))
    count = 0
    for column, i in enumerate(range(-extent, extent + 1)):
        x = i * (sqrt(3) / 2) * spacing
        # Cross the Y axis at -90° without a 180° reversal between adjacent columns.
        rows = range(-extent, extent + 1)
        for j in rows if i % 2 else reversed(rows):
            y = (j + (i % 2) / 2) * spacing
            distance = hypot(x, y)
            if distance > radius and not isclose(distance, radius, rel_tol=1e-14):
                continue
            count += 1
            if count > 100_000:
                raise ValueError("The projected disk exceeds 100,000 points.")
            azimuth = degrees(atan(y / x)) if x else -90.0
            tilt = degrees(asin(min(1.0, distance / shell_radius_mm)))
            if x < 0 or (x == 0 and y > 0):
                tilt = -tilt
            z = sqrt(max(0.0, shell_radius_mm**2 - distance**2))
            yield AngularPoint(j + extent, column, azimuth, tilt, x, y, z, grid.radial_axis == "base")


class PlanarMapping:
    """Move the robot through X/Y offsets from the origin, preserving Z and orientation."""
    def __init__(self, robot: CartesianRobot, acquisition: AcquisitionService) -> None:
        self.robot = robot
        self.acquisition = acquisition

    def run(
        self,
        origin: Pose,
        points: Iterable[PlanarPoint],
    ) -> Iterator[tuple[PlanarPoint, Pose, Measurement]]:
        for point in points:
            target = origin.translated(point.dx_mm, point.dy_mm)
            # The driver waits for movement completion before the service fires and measures.
            self.robot.move_to(target)
            # yield passes each result to the CLI, which saves it before continuing.
            yield point, target, self.acquisition.measure()


class CircularMapping:
    """Move the angular stage and measure; the positioner applies calibration."""
    def __init__(
        self,
        positioner: AngularPositioner,
        acquisition: AcquisitionService,
    ) -> None:
        self.positioner = positioner
        self.acquisition = acquisition

    def run(
        self, points: Iterable[AngularPoint]
    ) -> Iterator[tuple[AngularPoint, Measurement]]:
        for point in points:
            # In the CLI, positioner converts logical angles into servo commands.
            self.positioner.move_to(*point.motor_angles)
            yield point, self.acquisition.measure()
