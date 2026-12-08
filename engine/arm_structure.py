"""Condense the two hollow CAD beams to five elastic end coordinates per link.

The beam frame follows the undeformed link axes (longitudinal +Z). The end
coordinates are [ux, uy, rx, ry, rz], in m and rad. shape(s) gives the same
five quantities at a material cross-section. Static constraint modes follow
the measured varying section, with bending, transverse shear and torsion.
The packaged BRep slice table supplies the material mass distribution.
"""
import csv
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
ROBOT_DIR = ROOT / "assembly"
SECTIONS = ROBOT_DIR
MASS_FILE = ROBOT_DIR / "beam_mass_slices.csv"
# Part placements in the official zero assembly (occurrences 452238 and 452243).
# The world-zero beam root is the material centreline at the proximal end face.
BEAM_ROOTS = {2: (0.1340, 0., 0.1723), 3: (-0.0004, 0., 0.5973)}
CAD_X_SIGN = {2: -1, 3: 1}  # CAD +X measured along link -X/+X; CAD +Z along link +Y.
Z_CROSS = np.array([[0., -1.], [1., 0.]])


class Beam:
    """Clamped-root beam with a general tip force/moment and material mass slices."""

    def __init__(self, link, material, mass_slices):
        self.link = link
        self.root_world0_m = np.array(BEAM_ROOTS[link])
        self.length_m = float(material["length_m"])
        self.mass_slices = mass_slices
        sections = np.loadtxt(SECTIONS / f"link{link}_cad_sections.csv",
                              delimiter=",", skiprows=1, encoding="utf-8-sig")
        _, area, ix, iz, ixz = sections.T
        self.edges = np.linspace(0., self.length_m, len(sections) + 1)
        e, g = float(material["E_Pa"]), float(material["G_Pa"])
        cross = CAD_X_SIGN[link] * ixz
        tensor = np.stack((ix, cross, cross, iz), axis=1).reshape(-1, 2, 2) * 1e-12
        self.bend = np.linalg.inv(e * tensor)
        self.shear = 1 / (0.55 * g * area * 1e-6)
        # The polar area moment gives the torsion constant for circular tube
        # sections. This retains the existing polar approximation at drilled ends.
        self.twist = 1 / (g * (ix + iz) * 1e-12)
        self.compliance = self._cross_flexibility(self.length_m)
        self.stiffness = np.linalg.inv(self.compliance)

    def _cross_flexibility(self, s):
        """Response at station s to [Fx, Fy, Mx, My, Mz] at the material tip.

        A virtual transverse force at s gives section moment (s-x) ez×F.
        Multiplying its distribution with that of a real tip load expresses
        both rotations and transverse deflections by virtual work.
        """
        if not 0 <= s <= self.length_m:
            raise ValueError("A material station must lie in the beam span.")
        lo = self.edges[:-1]
        width = np.maximum(0., np.minimum(s, self.edges[1:]) - lo)
        mid = lo + 0.5 * width
        r = s - mid
        d = self.length_m - mid
        # Analytic line integration of the product of the two moment arms
        # for constant measured properties within each CAD sampling cell.
        rr = np.einsum("n,nij->ij", width, self.bend)
        ur = np.einsum("n,nij->ij", width * r, self.bend)
        ru = np.einsum("n,nij->ij", width * d, self.bend)
        uu = np.einsum("n,nij->ij", width * (r * d + width**2 / 12), self.bend)
        c = np.zeros((5, 5))
        c[:2, :2] = Z_CROSS.T @ uu @ Z_CROSS + np.eye(2) * (width @ self.shear)
        c[:2, 2:4] = Z_CROSS.T @ ur
        c[2:4, :2] = ru @ Z_CROSS
        c[2:4, 2:4] = rr
        c[4, 4] = width @ self.twist
        return c

    def shape(self, s_m):
        return self._cross_flexibility(s_m) @ self.stiffness

    def mass_stations(self, n=3):
        """Yield (s, m, COM_world0, I_COM_world0) for n groups of BRep slabs."""
        if n < 1 or len(self.mass_slices) % n:
            raise ValueError("Station count must divide the number of material slices.")
        for group in np.split(self.mass_slices, n):
            masses = group[:, 1]
            mass = masses.sum()
            com = np.average(group[:, 2:5], axis=0, weights=masses)
            x, y, z, xy, xz, yz = group[:, 5:].sum(axis=0)
            inertia = np.array([[x, xy, xz], [xy, y, yz], [xz, yz, z]])
            for m, delta in zip(masses, group[:, 2:5] - com):
                inertia += m * ((delta @ delta) * np.eye(3) - np.outer(delta, delta))
            yield com[2] - self.root_world0_m[2], mass, com, inertia


def beam_elements():
    """Return the link2 and link3 CAD beams indexed by integer link number."""
    slices = np.loadtxt(MASS_FILE, delimiter=",", skiprows=1)
    beams = {}
    with (SECTIONS / "link_stiffness.csv").open(encoding="utf-8-sig") as stream:
        for row in csv.DictReader(stream):
            link = int(row["part"][-1])
            beams[link] = Beam(link, row, slices[slices[:, 0] == link])
    return beams


