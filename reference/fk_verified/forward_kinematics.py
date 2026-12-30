import numpy as np


def translation(x, y, z):
    return np.array([
        [1, 0, 0, x],
        [0, 1, 0, y],
        [0, 0, 1, z],
        [0, 0, 0, 1]
    ], dtype=float)


def rotation_z(theta):
    c = np.cos(theta)
    s = np.sin(theta)

    return np.array([
        [c, -s, 0, 0],
        [s,  c, 0, 0],
        [0,  0, 1, 0],
        [0,  0, 0, 1]
    ], dtype=float)


def rotation_y(theta):
    c = np.cos(theta)
    s = np.sin(theta)

    return np.array([
        [ c, 0, s, 0],
        [ 0, 1, 0, 0],
        [-s, 0, c, 0],
        [ 0, 0, 0, 1]
    ], dtype=float)


def forward_kinematics(q):

    q = np.asarray(q, dtype=float)

    if q.shape != (5,) or not np.all(np.isfinite(q)):
        raise ValueError("Expected five finite joint angles")

    q1, q2, q3, q4, q5 = q

    T_base = translation(0.156, 0, 0)

    T1 = translation(0, 0, 0.077) @ rotation_z(q1)

    T2 = translation(0.033, 0, 0.070) @ rotation_y(-q2)

    T3 = translation(0, 0, 0.155) @ rotation_y(-q3)

    T4 = translation(0, 0, 0.135) @ rotation_y(-q4)

    T5 = translation(0, 0, 0.081) @ rotation_z(q5)

    T_tool = translation(0, 0, 0.090)

    T = T_base @ T1 @ T2 @ T3 @ T4 @ T5 @ T_tool

    return T


if __name__ == '__main__':

    np.set_printoptions(precision=6, suppress=True)

    q = [0, 0, 0, 0, 0]

    T = forward_kinematics(q)

    print("Joint angles:", q)

    print("\nTransformation matrix:")
    print(T)

    print("\nEnd-effector position:")
    print("X:", T[0, 3])
    print("Y:", T[1, 3])
    print("Z:", T[2, 3])

    print("\nOrientation matrix:")
    print(T[:3, :3])
