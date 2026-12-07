"""Generic navigation geometry; no encounter classification or rule-based control."""
from dataclasses import dataclass
import math
import numpy as np
from PoolSafety import HULL_RADIUS


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))

def world_velocity(state):
    u,v,_,_,_,h=np.asarray(state,dtype=float)
    return np.array([u*math.cos(h)-v*math.sin(h),u*math.sin(h)+v*math.cos(h)])


@dataclass(frozen=True)
class VesselContact:
    """Measured vessel data for relative swept-hull clearance checks."""
    vessel_id: str
    position: tuple
    velocity: tuple
    heading: float
    radius: float = HULL_RADIUS
