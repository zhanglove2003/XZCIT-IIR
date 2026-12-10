"""The previous geometry path exposes the original public API."""

from iir_lidar_geometry import geometry
from opi_robot.lidar_node import geometry as legacy


def test_legacy_geometry_reuses_shared_objects():
    for name in (
        'SECTOR_FRONT', 'SECTOR_LEFT', 'SECTOR_REAR', 'SECTOR_RIGHT',
        'ScanLayout', 'Sector', 'front_coverage', 'is_valid_range',
        'sector_coverage', 'wrap_deg', 'wrap_rad',
    ):
        assert getattr(legacy, name) is getattr(geometry, name), name
