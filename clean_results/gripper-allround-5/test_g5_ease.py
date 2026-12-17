"""The diagnostic must preserve travel, approach and nominal acceleration."""
import math
import numpy as np
from g5_ease import commands


def test_equal_transit():
    for accel in (.5,1.,2.):
        dt=.002
        a=np.array(list(commands(accel,dt)))
        assert abs(a.max()-accel)<1.e-4
        assert abs(a.min()+accel)<1.e-4
        v=np.cumsum(a)*dt
        assert abs(v[-1])<1.e-8
        assert math.isclose(np.sum(v)*dt,.09*accel,abs_tol=.0001)
        assert abs(a[0])+abs(a[-1])==0
