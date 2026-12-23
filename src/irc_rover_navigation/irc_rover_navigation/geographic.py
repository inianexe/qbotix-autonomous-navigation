"""Explicit geographic-to-map registration, never inferred from the first fix."""

import math
from pyproj import Transformer


class GeographicReference:
    def __init__(self, latitude, longitude, map_x, map_y, map_yaw):
        values = (latitude, longitude, map_x, map_y, map_yaw)
        if (
            not all(math.isfinite(x) for x in values)
            or not -90 < latitude < 90
            or not -180 <= longitude <= 180
        ):
            raise ValueError("Invalid geographic reference")
        self.project = Transformer.from_crs(
            "EPSG:4326",
            f"+proj=aeqd +lat_0={latitude} +lon_0={longitude} +datum=WGS84 +units=m",
            always_xy=True,
        )
        self.x = map_x
        self.y = map_y
        self.yaw = map_yaw

    def to_map(self, latitude, longitude):
        if (
            not math.isfinite(latitude)
            or not math.isfinite(longitude)
            or not -90 < latitude < 90
            or not -180 <= longitude <= 180
        ):
            raise ValueError("Invalid latitude/longitude")
        east, north = self.project.transform(longitude, latitude)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * east - s * north, self.y + s * east + c * north
