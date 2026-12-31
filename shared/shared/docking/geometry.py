"""Teaching and registration in the robot base frame. Units are metres and radians."""

import itertools
import math

import cv2
import numpy as np


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def compose(a, b):
    xy = np.asarray(a[:2]) + rot(a[2]) @ b[:2]
    return np.r_[xy, a[2] + b[2]]


def line_candidates(points):
    """Extract contiguous flat faces from ordered laser returns, splitting at corners."""
    points = np.asarray(points, float)
    check(
        points.ndim == 2 and points.shape[1] == 2 and np.isfinite(points).all(),
        'No usable laser returns',
    )
    lines = []
    groups = np.split(
        points, np.flatnonzero(np.linalg.norm(np.diff(points, axis=0), axis=1) > 0.11) + 1
    )
    while groups:
        p = groups.pop()
        if len(p) < 10:
            continue
        delta = p[-1] - p[0]
        normal = np.array([-delta[1], delta[0]]) / max(1e-9, np.linalg.norm(delta))
        deviations = np.abs((p - p[0]) @ normal)
        if deviations.max() > 0.025:
            i = int(deviations.argmax())
            if 0 < i < len(p) - 1:
                groups.extend([p[: i + 1], p[i:]])
            continue
        center = p.mean(axis=0)
        normal = np.linalg.eigh((p - center).T @ (p - center))[1][:, 0]
        if normal @ center < 0:
            normal *= -1
        d = float(normal @ center)
        rms = float(np.sqrt(np.mean(((p - center) @ normal) ** 2)))
        span = float(np.linalg.norm(delta))
        if span >= 0.30 and 0.12 < d < 5.5 and rms < 0.012:
            lines.append(
                dict(ends=p[[0, -1]].tolist(), normal=normal.tolist(), d=d, span=span, rms=rms)
            )
    return sorted(lines, key=lambda x: -x['span'])[:24]


def teach_lines(frame, indices):
    check(
        len(indices) == 2 and all(type(i) is int and 0 <= i < len(frame['lines']) for i in indices),
        'Choose two fixed lines',
    )
    faces = [frame['lines'][i] for i in indices]
    check(abs(np.linalg.det([l['normal'] for l in faces])) > 0.55, 'Choose less parallel lines')
    return {'faces': faces}


def locate_lines(model, frame):
    a, b = model['faces']
    solutions = []
    for x, y in itertools.permutations(frame['lines'], 2):
        pairs = [(a, x), (b, y)]
        normals = np.array([x['normal'], y['normal']])
        if abs(np.linalg.det(normals)) < 0.5:
            continue
        yaw = [
            math.atan2(np.linalg.det([i['normal'], j['normal']]), np.dot(i['normal'], j['normal']))
            for i, j in pairs
        ]
        if abs(yaw[0] - yaw[1]) > math.radians(1.5) or max(map(abs, yaw)) > 0.48:
            continue
        xy = np.linalg.solve(normals, [j['d'] - i['d'] for i, j in pairs])
        if np.linalg.norm(xy) > 0.50:
            continue
        angle = float(np.mean(yaw))
        # Require overlap along both physical segments, not just an infinite wall.
        for i, j in pairs:
            axis = np.array([-j['normal'][1], j['normal'][0]])
            lo, hi = sorted((np.asarray(i['ends']) @ rot(angle).T + xy) @ axis)
            l, h = sorted(np.asarray(j['ends']) @ axis)
            if min(hi, h) - max(lo, l) < min(0.25, 0.6 * min(i['span'], j['span'])):
                break
        else:
            solutions.append(
                (
                    np.r_[xy, angle],
                    dict(
                        support=2,
                        lines=[x['ends'], y['ends']],
                        residual=round(math.degrees(abs(yaw[0] - yaw[1])), 3),
                        unit='°',
                    ),
                )
            )
    check(len(solutions) == 1, 'Ambiguous or missing line pair')
    return solutions[0]


def mask_for(image, regions):
    """Select texture around points, lines or rings and inside rectangles."""
    check(isinstance(regions, list) and 0 < len(regions) <= 48, 'Select fixed features or an area')
    mask = np.zeros_like(image)
    for region in sorted(regions, key=lambda r: r['type'] == 'exclude'):
        typ = region['type']
        x, y, u, v = map(int, region['xy'])
        check(
            0 <= min(x, u)
            and max(x, u) < image.shape[1]
            and 0 <= min(y, v)
            and max(y, v) < image.shape[0],
            'Selection outside image',
        )
        if typ == 'point':
            cv2.circle(mask, (x, y), 32, 255, -1)
        elif typ == 'line':
            cv2.line(mask, (x, y), (u, v), color=255, thickness=36)
        elif typ == 'ring':
            cv2.ellipse(
                mask,
                ((x + u) // 2, (y + v) // 2),
                (abs(u - x) // 2, abs(v - y) // 2),
                0,
                0,
                360,
                255,
                32,
            )
        elif typ in ('area', 'exclude'):
            cv2.rectangle(mask, (x, y), (u, v), 0 if typ == 'exclude' else 255, -1)
        else:
            raise ValueError('Unknown selection tool')
    return mask


def features(image, mask=None):
    kp, desc = cv2.SIFT_create(nfeatures=1600, contrastThreshold=0.025).detectAndCompute(
        image, mask
    )
    check(len(kp) >= 12, 'Select more textured, stationary features')
    return np.float32([p.pt for p in kp]), desc


def teach_vision(frame, regions):
    """Build metric landmarks using a synchronized, rectified stereo pair."""
    left, right = frame['left'], frame['right']
    uv, desc = features(left, mask_for(left, regions))
    k = np.asarray(frame['K'])
    baseline = frame['baseline']
    check(0.015 < baseline < 0.5 and k[0, 0] > 0, 'Invalid stereo calibration')
    # Bidirectional epipolar template matching rejects ambiguous stereo matches.
    points, keep = [], []
    radius = 8
    height, width = left.shape
    max_shift = min(width // 3, int(k[0, 0] * baseline / 0.25))
    seen = set()
    for i, pixel in enumerate(uv):
        x, y = np.rint(pixel).astype(int)
        if not (radius + 4 < x < width - radius and radius <= y < height - radius):
            continue
        cell = (x // 8, y // 8)
        if cell in seen:
            continue
        row = slice(y - radius, y + radius + 1)
        lo = max(radius, x - max_shift)
        patch = left[row, x - radius : x + radius + 1]
        scores = cv2.matchTemplate(
            right[row, lo - radius : x + radius + 1], patch, cv2.TM_CCOEFF_NORMED
        )[0]
        j = int(scores.argmax())
        if j == 0 or j >= len(scores) - 1 or scores[j] < 0.82:
            continue
        if np.any(scores[np.abs(np.arange(len(scores)) - j) > 3] > scores[j] - 0.06):
            continue
        xr = lo + j
        reverse = cv2.matchTemplate(
            left[row, xr - radius : min(width, xr + max_shift + radius + 1)],
            right[row, xr - radius : xr + radius + 1],
            cv2.TM_CCOEFF_NORMED,
        )
        if abs(int(reverse.argmax()) + xr - x) > 1:
            continue
        a, b, c = scores[j - 1 : j + 2]
        disparity = x - xr - 0.5 * (a - c) / min(-1e-6, a - 2 * b + c)
        z = k[0, 0] * baseline / disparity
        if not 0.25 < z < 4.5:
            continue
        points.append(
            [(pixel[0] - k[0, 2]) * z / k[0, 0], (pixel[1] - k[1, 2]) * z / k[1, 1], z, 1]
        )
        seen.add(cell)
        keep.append(i)
        if len(keep) == 400:
            break
    check(len(keep) >= 12, 'Need ≥12 unambiguous stereo landmarks. Select more of the fixture')
    xyz = (np.asarray(points) @ frame['base_camera'].T)[:, :3]
    return dict(
        xyz=xyz.tolist(),
        desc=desc[keep].astype(np.uint8).tolist(),
        pixels=uv[keep].tolist(),
        regions=regions,
    )


def locate_vision(model, frame, observed=None):
    uv, descriptors = observed if observed is not None else features(frame['left'])
    matches = cv2.BFMatcher().knnMatch(np.float32(model['desc']), descriptors, k=2)
    unique = {}
    for m, n in matches:
        if m.distance < 0.73 * n.distance and (
            m.trainIdx not in unique or m.distance < unique[m.trainIdx].distance
        ):
            unique[m.trainIdx] = m
    check(len(unique) >= 10, 'Too few matching landmarks')
    xyz = np.float64(model['xyz'])[[m.queryIdx for m in unique.values()]]
    pixels = np.float64(uv[list(unique)])
    k = np.float64(frame['K'])
    ok, rv, tv, inliers = cv2.solvePnPRansac(
        xyz, pixels, k, None, iterationsCount=120, reprojectionError=3.0, flags=cv2.SOLVEPNP_EPNP
    )
    check(
        ok and inliers is not None and len(inliers) >= max(9, len(unique) * 0.55),
        'Inconsistent landmark geometry',
    )
    xyz, pixels = xyz[inliers.ravel()], pixels[inliers.ravel()]
    check(
        cv2.contourArea(cv2.convexHull(np.float32(pixels))) > 0.008 * frame['left'].size,
        'Landmarks too concentrated. Select more of the fixture',
    )
    rv, tv = cv2.solvePnPRefineLM(xyz, pixels, k, None, rv, tv)
    camera_goal = np.eye(4)
    camera_goal[:3, :3] = cv2.Rodrigues(rv)[0]
    camera_goal[:3, 3] = tv.ravel()
    goal = frame['base_camera'] @ camera_goal
    check(abs(goal[2, 3]) < 0.065 and goal[2, 2] > 0.996, 'Incompatible camera pose or fixture')
    # Refine on the base plane to remove weakly constrained pitch/height drift.
    pose = np.array([goal[0, 3], goal[1, 3], math.atan2(goal[1, 0], goal[0, 0])])
    camera = np.linalg.inv(frame['base_camera'])

    def project(q):
        p = xyz.copy()
        p[:, :2] = p[:, :2] @ rot(q[2]).T + q[:2]
        proj = (p @ camera[:3, :3].T + camera[:3, 3]) @ k.T
        check(np.all(proj[:, 2] > 0.1), 'Landmarks behind camera')
        return proj[:, :2] / proj[:, 2:]

    for _ in range(4):
        pred = project(pose)
        jac = np.stack(
            [((project(pose + d) - pred) / 1e-5).ravel() for d in np.eye(3) * 1e-5], axis=1
        )
        step, _, rank, singular = np.linalg.lstsq(jac, (pixels - pred).ravel(), rcond=None)
        check(rank == 3 and singular[-1] > 30, 'Poor landmark geometry')
        pose += step
    pred = project(pose)
    rms = np.sqrt(np.mean(np.sum((pixels - pred) ** 2, axis=1)))
    check(rms < 2.5, 'Reprojection error too large')
    return pose, dict(
        support=len(pixels),
        observed=pixels.tolist(),
        projected=pred.tolist(),
        residual=round(float(rms), 3),
        unit='px',
    )
