"""Lesson 20. Offline, in centimetres and cm². Does not communicate with ROS."""
import math

import numpy as np


def predict(x, p, dx, q):
    """1-D additive motion, independent process noise of variance q."""
    if not all(map(math.isfinite, (x, p, dx, q))) or min(p, q) < 0:
        raise ValueError('Expected finite values and nonnegative variances')
    return x + dx, p + q


def correct(x, p, z, r):
    """One direct observation of the same position. Return mean, variance, gain."""
    if not all(map(math.isfinite, (x, p, z, r))) or p < 0 or r <= 0:
        raise ValueError('Expected finite values, P >= 0 and R > 0')
    k = p / (p + r)
    return x + k * (z - x), (1 - k) * p, k


def corridor_update(x, p, z, angle_deg, sigma_along, sigma_across):
    """2-D projection onto corridor axes. None skips the unobservable axis."""
    theta = math.radians(angle_deg)
    along = [math.cos(theta), math.sin(theta)]
    across = [-along[1], along[0]]
    h = np.array([across] if sigma_along is None else [along, across])
    sigmas = np.array([sigma_across] if sigma_along is None else [sigma_along, sigma_across])
    if not np.all(np.isfinite(sigmas)) or np.any(sigmas <= 0):
        raise ValueError('Use positive standard deviations or skip the along axis')
    r = np.diag(sigmas ** 2)
    # z and x are in the same fixed frame. Measure only the retained projections.
    innovation = h @ (z - x)
    s = h @ p @ h.T + r
    k = np.linalg.solve(s, h @ p).T
    a = np.eye(2) - k @ h
    return x + k @ innovation, a @ p @ a.T + k @ r @ k.T


def main():
    # The prediction has standard deviation 2 cm after adding motion noise.
    x, p = predict(0., 1., 20., 3.)
    print('Prediction 20 cm, sigma 2 cm. Observation 30 cm.')
    for sigma in (10., 2., 1.):
        mean, var, k = correct(x, p, 30., sigma ** 2)
        print(f'sigma_z={sigma:4.1f}  K={k:.4f}  x={mean:.3f} cm  sigma={math.sqrt(var):.3f} cm')

    # Rounded outputs from the previous synthetic trial, not independent new samples.
    print('Lesson 19: three independent examples, each starts at x=20 cm.')
    for scene, z in [('parallel', -.0076), ('end', 20.0814), ('recess', 24.3270)]:
        mean, _, _ = correct(x, p, z, 1. ** 2)
        print(f'{scene:10} z={z:+.4f} cm  assuming sigma_z=1 cm: {mean:.3f} cm')
    print('Without an along-wall measurement: keep the prediction and its uncertainty.')

    # Identical discrepancy in each map axis, but rotate the corridor.
    print('Correction (cm) for innovation [10, 10], using only the across-wall component:')
    for angle in (0, 45, 90):
        delta, posterior = corridor_update(np.zeros(2), np.eye(2) * p, np.array([10., 10.]),
                                           angle, None, 1.)
        print(f'{angle:2} deg   dx={delta[0]:.2f} dy={delta[1]:.2f}  P (cm^2)={posterior.round(2).tolist()}')


if __name__ == '__main__':
    main()
