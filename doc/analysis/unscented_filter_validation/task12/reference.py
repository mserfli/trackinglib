"""Independent double-precision reference for corrected five-step CV/CA fixtures.

Uses NumPy (existing visualization environment), not trackinglib. Central
finite differences of the geometric transform supply both Jacobians; no
production Jacobian or covariance routine is reused. Run from repository root.
"""
import json
import numpy as np


def jacobian(f, x, step=1e-5):
    return np.column_stack([(f(x + step * e) - f(x - step * e)) / (2 * step)
                            for e in np.eye(len(x))])


def displacement(motion):
    v, a, w = motion
    angle = w * 0.1
    chord = (2 * v * 0.1 + a * 0.01) * np.sinc(angle / (2 * np.pi)) / 2
    return np.array([chord * np.cos(angle / 2), chord * np.sin(angle / 2), angle])


def frame(x, delta):
    c, s = np.cos(delta[2]), np.sin(delta[2])
    rotation = np.array([[c, s], [-s, c]])
    pairs = x.reshape(2, -1).copy()
    pairs[:, 0] = rotation @ (pairs[:, 0] + [1, 0] - delta[:2]) - [1, 0]
    pairs[:, 1:] = rotation @ pairs[:, 1:]
    return pairs.flatten()


def reference(n, legacy=False):
    motion = np.array([2., 1., 0.1])
    delta = displacement(motion)
    j = jacobian(displacement, motion)
    pe = j @ np.diag(np.array([0.1, 0.1, 0.02]) ** 2) @ j.T
    x = np.array([10., 2., 0., 0.] if n == 4 else [10., 2., 2., 0.0125, 0.05, 0.1])
    p = np.diag([5., 1., 1., 0.1] if n == 4 else [5., 1., 1., 1., 0.1, 1.])
    block = np.array([[1., .1], [0., 1.]]) if n == 4 else np.array([[1., .1, .005], [0., 1., .1], [0., 0., 1.]])
    a = np.kron(np.eye(2), block)
    g = np.kron(np.eye(2), np.array([[.005], [.1]]) if n == 4 else np.array([[.005], [.1], [1.]]))
    q = np.eye(2) * (10. if n == 4 else 1.)
    for _ in range(5):
        go = jacobian(lambda state: frame(state, delta), x)
        ge = jacobian(lambda ds: frame(x, ds), delta)
        if legacy:
            ge[n // 2, 1] *= -1
        p = a @ (go @ p @ go.T + ge @ pe @ ge.T) @ a.T + g @ q @ g.T
        x = a @ frame(x, delta)
    return dict(state=x.tolist(), covariance=p.tolist())


if __name__ == '__main__':
    print(json.dumps({name: dict(corrected=reference(n), legacy=reference(n, True))
                      for name, n in [('CV', 4), ('CA', 6)]}, indent=2))
