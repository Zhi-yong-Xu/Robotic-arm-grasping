"""Detection and monocular geometry shared by PBVS and four-corner IBVS."""
from typing import NamedTuple

import numpy as np


class TagSpec(NamedTuple):
    tag_id: int
    name: str
    size: float  # black square side length, excluding the white quiet zone (m)


TAGS = (
    TagSpec(10, 'Cube top', .0285),
    TagSpec(11, 'Cube side', .0285),
    TagSpec(12, 'Slide', .024),
    TagSpec(13, 'Place', .036),
    TagSpec(14, 'Slide aux', .024),
)
# Decode order: printed upper-left, upper-right, lower-right, lower-left.
# +X points to the printed right, +Y to the printed top, and +Z out of the paper.
UNIT_CORNERS = .5 * np.array([[-1., 1., 0.], [1., 1., 0.], [1., -1., 0.], [-1., -1., 0.]])


class TagPose(NamedTuple):
    center: np.ndarray  # optical XYZ
    corners: np.ndarray  # measured RGB rays scaled by estimated optical corner depths
    offsets: np.ndarray  # ordered marker-corner offsets, expressed in world axes
    normal: np.ndarray  # outward world normal


class ArucoTracker:
    def __init__(self, focal, principal):
        # Imported here so the nonvisual physics comparison does not require OpenCV.
        try:
            import cv2 as cv
        except ImportError as exc:
            raise RuntimeError('Install opencv-python>=4.8 for ArUco vision') from exc
        if not hasattr(getattr(cv, 'aruco', None), 'ArucoDetector'):
            raise RuntimeError('ArUco vision requires OpenCV >= 4.8 with cv2.aruco.ArucoDetector')
        self.cv = cv
        self.focal = focal
        self.principal = principal
        self.K = np.array([[focal, 0., principal[0]], [0., focal, principal[1]], [0., 0., 1.]])
        p = cv.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv.aruco.CORNER_REFINE_SUBPIX
        p.cornerRefinementWinSize = 3
        self.detector = cv.aruco.ArucoDetector(cv.aruco.getPredefinedDictionary(cv.aruco.DICT_4X4_50), p)

    def detect(self, rgb):
        """Return an unambiguous, sufficiently resolved quad for each configured ID."""
        cv = self.cv
        gray = cv.cvtColor(rgb, cv.COLOR_RGB2GRAY)
        quads, ids, _ = self.detector.detectMarkers(gray)
        if ids is None:
            return {}
        ids = np.asarray(ids).ravel()
        supported = {spec.tag_id for spec in TAGS}
        found = {}
        for tag_id, quad in zip(ids, quads):
            if tag_id not in supported or np.count_nonzero(ids == tag_id) != 1:
                continue
            corners = quad.reshape(4, 2).astype(float)
            if (np.isfinite(corners).all() and np.all(corners >= 2)
                    and np.all(corners < np.array(gray.shape[::-1]) - 2)
                    and np.min(np.linalg.norm(np.roll(corners, -1, axis=0) - corners, axis=1)) >= 7
                    and cv.contourArea(quad) >= 52):
                found[int(tag_id)] = self._refine_border(gray, corners)
        return found

    def _refine_border(self, gray, corners):
        """Fit the four black/white outer edges instead of the rounded corner pixels."""
        edge = np.roll(corners, -1, axis=0) - corners
        lengths = np.linalg.norm(edge, axis=1)
        normal = np.column_stack((edge[:, 1], -edge[:, 0])) / lengths[:, None]
        along = np.linspace(.16, .84, 15)
        across = np.linspace(-2., 2., 17)
        base = corners[:, None, :] + along[None, :, None] * edge[:, None, :]
        grid = (base[:, :, None, :] + across[None, None, :, None] * normal[:, None, None, :])
        maps = grid.reshape(60, 17, 2).astype(np.float32)
        samples = self.cv.remap(gray, maps[:, :, 0], maps[:, :, 1], self.cv.INTER_LINEAR)
        steps = np.maximum(np.diff(samples.reshape(4, 15, 17).astype(float), axis=2), 0.)
        delta = (steps @ ((across[:-1] + across[1:]) / 2)) / np.maximum(steps.sum(axis=2), 1.)
        normals = normal.copy()
        anchors = corners.copy()
        for i in range(4):
            valid = steps[i].sum(axis=1) >= 90.
            if np.count_nonzero(valid) < 7:
                return corners
            values = delta[i, valid]
            valid &= np.abs(delta[i] - np.median(values)) <= .65
            if np.count_nonzero(valid) < 7:
                return corners
            points = base[i, valid] + delta[i, valid, None] * normal[i]
            anchors[i] = points.mean(axis=0)
            tangent = (along[valid] - np.mean(along[valid])) @ (points - anchors[i])
            normals[i] = np.array([tangent[1], -tangent[0]]) / np.linalg.norm(tangent)
        lines = np.stack((np.roll(normals, 1, axis=0), normals), axis=1)
        if min(np.abs(np.linalg.det(lines))) < .12:
            return corners
        c = np.einsum('ij,ij->i', normals, anchors)
        fitted = np.linalg.solve(lines, np.column_stack((np.roll(c, 1), c))[..., None])[..., 0]
        return fitted if np.max(np.linalg.norm(fitted - corners, axis=1)) <= 2.2 else corners

    def measure(self, pixels, size, basis, rotation, origin, *, plane_z=None):
        """Fit translation with the calibrated orientation; allow free pose for tilted cubes."""
        xy = (pixels - self.principal) / self.focal
        local = size * UNIT_CORNERS
        offsets = local @ basis.T
        optical = offsets @ rotation
        a = np.zeros((8, 3))
        a[::2, 0] = a[1::2, 1] = 1.
        a[:, 2] = -xy.ravel()
        b = (xy * optical[:, 2:] - optical[:, :2]).ravel()
        if plane_z is None:
            center = np.linalg.lstsq(a, b, rcond=None)[0]
        else:
            # Slide/placement stickers have calibrated world Z, not calibrated world X/Y.
            base = (plane_z - origin[2]) * rotation[2]
            tangents = rotation[:2].T
            center = base + tangents @ np.linalg.lstsq(a @ tangents, b - a @ base, rcond=None)[0]
        fit = center + optical
        normal = basis[:, 2]
        if self._reprojection(fit, xy) > .95:
            if plane_z is not None:
                return None
            # IPPE returns both planar pose candidates. Use the reprojection error
            # and prefer the calibrated face direction when the errors are close.
            cv = self.cv
            count, rvecs, tvecs, _ = cv.solvePnPGeneric(local, pixels, self.K, None,
                                                       flags=cv.SOLVEPNP_IPPE_SQUARE)
            candidates = []
            if not count:
                return None
            for rvec, tvec in zip(rvecs, tvecs):
                r = cv.Rodrigues(rvec)[0]
                p = tvec.ravel()
                points = local @ r.T + p
                err = self._reprojection(points, xy)
                n = rotation @ r[:, 2]
                if err <= 1.2 and r[:, 2] @ p < 0 and n @ normal > .65:
                    candidates.append((err + .6 * (1. - n @ normal), p, points, local @ r.T @ rotation.T, n))
            if not candidates:
                return None
            _, center, fit, offsets, normal = min(candidates, key=lambda item: item[0])
        corners = np.column_stack((xy, np.ones(4))) * fit[:, 2:]
        return TagPose(center, corners, offsets, normal)

    def _reprojection(self, points, xy):
        if not np.isfinite(points).all() or min(points[:, 2]) <= .014:
            return np.inf
        residual = points[:, :2] / points[:, 2:] - xy
        return self.focal * np.linalg.norm(residual) / 2
