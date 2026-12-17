"""WGS84 local ENU projection without external geodesy dependencies.

The greenhouse spans only a few tens of metres, but the projection is still
done through ECEF so that longitude scaling and altitude are handled exactly
rather than with a latitude-dependent metres-per-degree approximation.
"""

import math
from typing import Sequence, Tuple

WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)


def _check_lla(lla: Sequence[float]) -> Tuple[float, float, float]:
    if len(lla) != 3:
        raise ValueError('LLA must contain [latitude, longitude, altitude]')
    lat, lon, alt = (float(value) for value in lla)
    if not all(math.isfinite(value) for value in (lat, lon, alt)):
        raise ValueError('LLA contains a non-finite value')
    if not -90.0 <= lat <= 90.0:
        raise ValueError('latitude out of range')
    if not -180.0 <= lon <= 180.0:
        raise ValueError('longitude out of range')
    return lat, lon, alt


def lla_to_ecef(lla: Sequence[float]) -> Tuple[float, float, float]:
    """Convert WGS84 latitude/longitude/altitude (degrees, metres) to ECEF."""
    lat_deg, lon_deg, alt = _check_lla(lla)
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    sin_lat = math.sin(lat)
    cos_lat = math.cos(lat)
    sin_lon = math.sin(lon)
    cos_lon = math.cos(lon)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    x = (n + alt) * cos_lat * cos_lon
    y = (n + alt) * cos_lat * sin_lon
    z = (n * (1.0 - WGS84_E2) + alt) * sin_lat
    return x, y, z


def ecef_to_lla(ecef: Sequence[float]) -> Tuple[float, float, float]:
    """Convert ECEF metres to WGS84 latitude/longitude/altitude."""
    x, y, z = (float(value) for value in ecef)
    if not all(math.isfinite(value) for value in (x, y, z)):
        raise ValueError('ECEF contains a non-finite value')
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    if p < 1e-9:
        lat = math.copysign(math.pi / 2.0, z)
        alt = abs(z) - WGS84_A * (1.0 - WGS84_F)
        return math.degrees(lat), math.degrees(lon), alt

    lat = math.atan2(z, p * (1.0 - WGS84_E2))
    alt = 0.0
    for _ in range(12):
        sin_lat = math.sin(lat)
        n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
        alt = p / math.cos(lat) - n
        updated = math.atan2(
            z, p * (1.0 - WGS84_E2 * n / (n + alt)))
        if abs(updated - lat) < 1e-13:
            lat = updated
            break
        lat = updated
    sin_lat = math.sin(lat)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    alt = p / math.cos(lat) - n
    return math.degrees(lat), math.degrees(lon), alt


def _ecef_to_enu_matrix(origin_lla: Sequence[float]):
    lat = math.radians(float(origin_lla[0]))
    lon = math.radians(float(origin_lla[1]))
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    sin_lon, cos_lon = math.sin(lon), math.cos(lon)
    return (
        (-sin_lon, cos_lon, 0.0),
        (-sin_lat * cos_lon, -sin_lat * sin_lon, cos_lat),
        (cos_lat * cos_lon, cos_lat * sin_lon, sin_lat),
    )


class EnuProjector:
    """Reusable WGS84->ENU projector with precomputed origin constants."""

    __slots__ = ('origin_lla', '_origin_ecef', '_matrix')

    def __init__(self, origin_lla: Sequence[float]):
        self.origin_lla = _check_lla(origin_lla)
        self._origin_ecef = lla_to_ecef(self.origin_lla)
        self._matrix = _ecef_to_enu_matrix(self.origin_lla)

    def to_enu(self, lla: Sequence[float]) -> Tuple[float, float, float]:
        """Project one WGS84 point into the precomputed local ENU frame."""
        x, y, z = lla_to_ecef(lla)
        dx = x - self._origin_ecef[0]
        dy = y - self._origin_ecef[1]
        dz = z - self._origin_ecef[2]
        matrix = self._matrix
        east = matrix[0][0] * dx + matrix[0][1] * dy + matrix[0][2] * dz
        north = matrix[1][0] * dx + matrix[1][1] * dy + matrix[1][2] * dz
        up = matrix[2][0] * dx + matrix[2][1] * dy + matrix[2][2] * dz
        return east, north, up

    def to_lla(self, enu: Sequence[float]) -> Tuple[float, float, float]:
        """Project a local ENU point back to WGS84 lat/lon/altitude."""
        east, north, up = (float(value) for value in enu)
        if not all(math.isfinite(value) for value in (east, north, up)):
            raise ValueError('ENU contains a non-finite value')
        matrix = self._matrix
        # The ENU rotation is orthonormal, so its inverse is its transpose.
        dx = matrix[0][0] * east + matrix[1][0] * north + matrix[2][0] * up
        dy = matrix[0][1] * east + matrix[1][1] * north + matrix[2][1] * up
        dz = matrix[0][2] * east + matrix[1][2] * north + matrix[2][2] * up
        origin = self._origin_ecef
        return ecef_to_lla((origin[0] + dx, origin[1] + dy, origin[2] + dz))


def lla_to_enu(lla: Sequence[float],
               origin_lla: Sequence[float]) -> Tuple[float, float, float]:
    """Project one WGS84 point into the local ENU frame of ``origin_lla``."""
    return EnuProjector(origin_lla).to_enu(lla)


def enu_to_lla(enu: Sequence[float],
               origin_lla: Sequence[float]) -> Tuple[float, float, float]:
    """Project a local ENU point back to WGS84 latitude/longitude/altitude."""
    return EnuProjector(origin_lla).to_lla(enu)
