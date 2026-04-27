"""Quaternion and vector math helpers.

Quaternion convention: numpy array [x, y, z, w] (w = scalar part),
matching BulletSharp.Math used by the original C# code.
"""

import numpy as np


def quat_identity() -> np.ndarray:
    return np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)


def quat_conjugate(q: np.ndarray) -> np.ndarray:
    return np.array([-q[0], -q[1], -q[2], q[3]], dtype=np.float64)


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ], dtype=np.float64)


def quat_length(q: np.ndarray) -> float:
    return float(np.linalg.norm(q))


def quat_normalize(q: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(q)
    if n < 1e-12:
        return quat_identity()
    return q / n


def embedded_vector(v: np.ndarray) -> np.ndarray:
    """Embed a 3-vector as a quaternion with zero scalar part."""
    return np.array([v[0], v[1], v[2], 0.0], dtype=np.float64)


def imaginary_part(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], q[1], q[2]], dtype=np.float64)


def rotate_vector_by_quat(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Rotate a 3-vector by a unit quaternion: q * v * q^-1."""
    v_q = embedded_vector(v)
    return imaginary_part(quat_mul(quat_mul(q, v_q), quat_conjugate(q)))


def discrete_darboux_vector(q1: np.ndarray, q2: np.ndarray, rod_length: float) -> np.ndarray:
    """Discrete Darboux vector between two orientations.

    Ω = (2/l) * imag( conj(q1) * q2 )
    """
    tmp = quat_mul(quat_conjugate(q1), q2)
    return (2.0 / rod_length) * imaginary_part(tmp)


def darboux_sign_factor(current: np.ndarray, rest: np.ndarray) -> float:
    """Sign factor that resolves the double-cover ambiguity of unit quaternions."""
    diff = float(np.dot(current - rest, current - rest))
    summ = float(np.dot(current + rest, current + rest))
    return 1.0 if diff <= summ else -1.0


def random_unit_quaternion(rng: np.random.Generator) -> np.ndarray:
    q = rng.standard_normal(4)
    return quat_normalize(q)


WORLD_BASIS = np.array([
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
], dtype=np.float64)  # e_1, e_2, e_3 as embedded quaternions
