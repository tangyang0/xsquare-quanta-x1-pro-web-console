"""Six joint offsets in metres; each adapter chooses its base frame and TCP."""

import numpy as np

OFFSETS = np.array(
    [
        [0.0, 0.0, 0.0],
        [0.025, 0.0, 0.0],
        [-0.260, 0.0, 0.0],
        [0.2315, 0.0, 0.075],
        [0.0825, 0.0, 0.085],
        [0.0395, 0.0, -0.0945],
    ]
)
AXES = np.eye(3)[[2, 1, 1, 1, 2, 0]]
OFFSETS.flags.writeable = AXES.flags.writeable = False
