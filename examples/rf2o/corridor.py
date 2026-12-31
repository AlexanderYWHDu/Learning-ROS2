"""Lesson 19. Ideal point-to-line matching with known wall associations, offline only."""
import math

import numpy as np

# (normal axis, line coordinate, lower and upper limits on the other axis).
# x points along the corridor. The side walls are one metre from the centre.
SCENES = {
    'parallel': [(1, -1., -20., 20.), (1, 1., -20., 20.)],
    'end': [(1, -1., -20., 2.), (1, 1., -20., 2.), (0, 2., -1., 1.)],
    'recess': [(1, -1., -20., 20.), (1, 1., -20., .55),
               (0, .55, 1., 1.4), (1, 1.4, .55, 1.15),
               (0, 1.15, 1., 1.4), (1, 1., 1.15, 20.)],
}


def scan(scene, pose):
    """Simulate 400 rays with 4 m range. Return ranges, sensor points and wall IDs."""
    x, y, yaw = pose
    angles = np.arange(400) * (math.tau / 400)
    directions = np.column_stack((np.cos(angles + yaw), np.sin(angles + yaw)))
    distances = np.full(400, np.inf)
    ids = np.full(400, -1)
    for i, (axis, coord, lo, hi) in enumerate(SCENES[scene]):
        d = directions[:, axis]
        t = np.divide(coord - pose[axis], d, out=np.zeros(400), where=np.abs(d) > 1e-10)
        along = pose[1-axis] + t * directions[:, 1-axis]
        keep = (t > 0.) & (t <= 4.) & (t < distances) & (lo <= along) & (along <= hi)
        distances[keep], ids[keep] = t[keep], i
    valid = ids >= 0
    local = np.column_stack((np.cos(angles[valid]), np.sin(angles[valid])))
    return distances, local * distances[valid, None], ids[valid]


def pairs(scene, actual=(.2, 0., 0.)):
    """Treat each observed reference wall as a line. Use simulator IDs for matching."""
    _, reference, old_ids = scan(scene, (0., 0., 0.))
    _, current, ids = scan(scene, actual)
    common = np.isin(ids, old_ids)
    ids = ids[common]
    # A point anywhere on each reference line suffices, since we only project
    # errors onto its normal. In real data both the normals and matches need estimation.
    origins = {k: reference[old_ids == k].mean(axis=0) for k in np.unique(old_ids)}
    q = np.array([origins[k] for k in ids])
    n = np.eye(2)[[SCENES[scene][k][0] for k in ids]]
    return current[common], q, n


def linearize(data, guess):
    p, q, n = data
    x, y, yaw = guess
    c, s = math.cos(yaw), math.sin(yaw)
    rotated = p @ np.array([[c, s], [-s, c]])
    residual = np.sum(n * (rotated + [x, y] - q), axis=1)
    angular = -n[:, 0] * rotated[:, 1] + n[:, 1] * rotated[:, 0]
    return residual, np.column_stack((n, angular))


def match(data):
    estimate = np.zeros(3)
    for _ in range(10):
        residual, jac = linearize(data, estimate)
        step, _, rank, _ = np.linalg.lstsq(jac, -residual, rcond=None)
        estimate += step
        if np.linalg.norm(step) < 1e-10:
            break
    # Report a local null direction, not a fabricated zero displacement.
    null = np.linalg.svd(jac, full_matrices=False)[2][rank:]
    if rank < 3:
        estimate[np.linalg.norm(null, axis=0) > 1e-8] = np.nan
    return estimate, rank


def rms_cm(data, guess):
    residual, _ = linearize(data, guess)
    return 100 * np.sqrt(np.mean(residual ** 2))


def main():
    print('Truth: +20 cm along x. RMS point-to-line distance in cm.')
    print('scene      x-rays/all  rank    x(cm)    guess=0    guess=20    guess=40')
    for scene in SCENES:
        data = pairs(scene)
        estimate, rank = match(data)
        x = f'{100 * estimate[0]:.2f}' if np.isfinite(estimate[0]) else 'unknown'
        scores = [rms_cm(data, (dx, 0., 0.)) for dx in (0., .2, .4)]
        count = int(data[2][:, 0].sum())
        print(f'{scene:10} {count:3}/{len(data[0])}    {rank}/3 {x:>9}  '
              + ' '.join(f'{score:10.3f}' for score in scores))


if __name__ == '__main__':
    main()
