"""Lesson 21: planar bicycle EKF. Offline examples, metres and radians."""
import math
import numpy as np

WHEELBASE = .145


def motion(pose, v, steering, dt):
    """One forward Euler step at the rear axle. F = df/dpose; G = df/d[v, steering]."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    distance = v * dt
    curvature = math.tan(steering) / WHEELBASE
    predicted = np.array([x + distance*c, y + distance*s,
                          math.remainder(yaw + distance*curvature, math.tau)])
    F = np.array([[1., 0., -distance*s],
                  [0., 1.,  distance*c],
                  [0., 0.,          1.]])
    G = np.array([[dt*c, 0.],
                  [dt*s, 0.],
                  [dt*curvature, distance / (WHEELBASE * math.cos(steering)**2)]])
    return predicted, F, G


def predict(pose, P, v, steering, dt, M):
    """M is covariance of the speed and steering errors for this one step."""
    predicted, F, G = motion(pose, v, steering, dt)
    Q = G @ M @ G.T
    return predicted, F @ P @ F.T + Q


def observe_y(pose, P, measured_y, variance):
    """Independent y-position measurement, not a raw laser beam."""
    if not math.isfinite(measured_y) or not math.isfinite(variance) or variance <= 0:
        raise ValueError('Expected finite position and positive variance')
    H = np.array([[0., 1., 0.]])
    R = np.array([[variance]])
    K = (P @ H.T) / (H @ P @ H.T + R)
    corrected = pose + K[:, 0] * (measured_y - pose[1])
    corrected[2] = math.remainder(corrected[2], math.tau)
    A = np.eye(3) - K @ H
    return corrected, A @ P @ A.T + K @ R @ K.T, K[:, 0]


def demo():
    angle = math.radians(5)
    print(f'Fixed 5 deg offset: {300*math.sin(angle):.3f} cm sideways in 3 m')
    pose = np.zeros(3)
    P = np.diag([.01**2, .01**2, angle**2])
    # Deliberately isolate the initial heading uncertainty, without new process noise.
    for step in range(1, 31):
        pose, P = predict(pose, P, .1, 0., 1., np.zeros((2, 2)))
        if step in (10, 20, 30):
            print(f'x={pose[0]:.1f} m   sigma_y={100*math.sqrt(P[1,1]):.2f} cm'
                  f'   cov(y,yaw)={P[1,2]:.6f} m*rad')
    pose, P, K = observe_y(pose, P, .10, .02**2)
    print('K for an independent lateral observation:', K.round(5))
    print(f'y={100*pose[1]:.3f} cm, yaw={math.degrees(pose[2]):.3f} deg, '
          f'sigma_y={100*math.sqrt(P[1,1]):.3f} cm')
    # Independent numerical check of the linearized standard deviation.
    rng = np.random.default_rng(21)
    y = rng.normal(0., .01, 100000) + 3*np.sin(rng.normal(0., angle, 100000))
    print(f'Monte Carlo before correction: sigma_y={100*np.std(y, ddof=1):.2f} cm')


if __name__ == '__main__':
    demo()
