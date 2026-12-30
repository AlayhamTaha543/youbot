import sys
from pathlib import Path

import numpy as np


FK_DIRECTORY = (
    Path(__file__).resolve().parent.parent
    / "fk_verified"
)

sys.path.insert(0, str(FK_DIRECTORY))

from forward_kinematics import (
    forward_kinematics,
    translation
)


TCP_OFFSET = 0.031


def forward_kinematics_tcp(q):

    T_fk = forward_kinematics(q)

    T_offset = translation(
        0, 0, TCP_OFFSET
    )

    T_tcp = T_fk @ T_offset

    return T_tcp


if __name__ == "__main__":

    np.set_printoptions(
        precision=9,
        suppress=True
    )

    q = [0, 0, 0, 0, 0]

    T_fk = forward_kinematics(q)

    T_tcp = forward_kinematics_tcp(q)

    print("Joint angles:", q)

    print("\nOld FK:")
    print(T_fk)

    print("\nTCP FK:")
    print(T_tcp)

    print("\nTCP position (mm):")
    print(T_tcp[:3, 3] * 1000)

    print("\nOffset magnitude (mm):")
    print(
        np.linalg.norm(
            T_tcp[:3, 3] - T_fk[:3, 3]
        ) * 1000
    )
