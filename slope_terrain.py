"""Shared finite ramp geometry for MJCF visuals and analytic wheel contact (SI)."""
from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET

import numpy as np


@dataclass(frozen=True)
class RampTerrain:
    start_x: float = 1.5
    center_y: float = 0.0
    width: float = 3.0
    gentle_length: float = 2.0
    main_length: float = 3.0
    platform_length: float = 2.0
    gentle_deg: float = 3.0
    main_deg: float = 12.0

    def sections(self):
        x, z = self.start_x, 0.0
        for name, length, angle in (
            ('gentle', self.gentle_length, self.gentle_deg),
            ('main', self.main_length, self.main_deg),
            ('platform', self.platform_length, 0.0),
        ):
            slope = math.tan(math.radians(angle))
            yield name, x, x + length, z, slope
            x, z = x + length, z + slope * length

    def surface(self, x, y):
        """Top surface height and outward normal; floor outside ramp footprint."""
        if abs(y - self.center_y) <= self.width / 2:
            for _, x0, x1, z0, slope in self.sections():
                if x0 <= x <= x1:
                    n = np.array([-slope, 0.0, 1.0])
                    return z0 + slope * (x - x0), n / np.linalg.norm(n)
        return 0.0, np.array([0.0, 0.0, 1.0])

    def add_visuals(self, asset, worldbody):
        """Solid wedge meshes with exactly the same piecewise planar tops."""
        for index, (name, x0, x1, z0, slope) in enumerate(self.sections()):
            z1 = z0 + (x1 - x0) * slope
            ys = (self.center_y - self.width / 2, self.center_y + self.width / 2)
            vertices = [(x, y, z) for y in ys for x, top in ((x0, z0), (x1, z1))
                        for z in (-0.035, top)]
            mesh = 'ramp_' + name
            ET.SubElement(asset, 'mesh', name=mesh,
                          vertex=' '.join(str(v) for p in vertices for v in p))
            ET.SubElement(worldbody, 'geom', name=mesh, type='mesh', mesh=mesh,
                          rgba=('0.28 0.42 0.47 1', '0.42 0.45 0.28 1',
                                '0.32 0.40 0.35 1')[index],
                          contype='0', conaffinity='0')
            ET.SubElement(worldbody, 'site', name=mesh + '_label', type='sphere',
                          pos=f'{(x0+x1)/2} {self.center_y+self.width/2} {(z0+z1)/2+.03}',
                          size='.015', rgba='0.9 0.85 0.5 1')


DEFAULT_TERRAIN = RampTerrain()
