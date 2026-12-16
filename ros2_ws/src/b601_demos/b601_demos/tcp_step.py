"""TCP increments in base axes. Rotation about the measured TCP, opening in metres."""
from dataclasses import dataclass
import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class TcpStep:
    xyz_m: tuple = (0., 0., 0.)
    rotvec_rad: tuple = (0., 0., 0.)
    aperture_m: float | None = None

    def apply(self, position, axes, aperture):
        orientation = Rotation.from_rotvec(self.rotvec_rad).as_matrix() @ axes
        return (np.add(position, self.xyz_m), orientation,
                aperture if self.aperture_m is None else self.aperture_m)

    @classmethod
    def between(cls, start, end):
        xyz, axes, aperture = start
        dest, wrist, opening = end
        rot = Rotation.from_matrix(wrist @ axes.T).as_rotvec()
        return cls(tuple(np.subtract(dest, xyz)), tuple(rot), opening if opening != aperture else None)

    def verbs(self, opening):
        names = [axis + ('+' if x > 0 else '-') for axis, x in
                 zip(('x','y','z','rx','ry','rz'), (*self.xyz_m, *self.rotvec_rad), strict=True) if x]
        if self.aperture_m is not None and self.aperture_m != opening:
            names.append('open' if self.aperture_m > opening else 'close')
        return names
