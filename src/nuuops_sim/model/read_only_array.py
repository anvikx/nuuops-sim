import numpy as np
from numpy.typing import NDArray


def read_only_copy(values: NDArray[np.float64]) -> NDArray[np.float64]:
    """Copies so a writable view held by the caller cannot change the value object."""
    copy = np.array(values, dtype=np.float64, copy=True)
    copy.flags.writeable = False
    return copy
