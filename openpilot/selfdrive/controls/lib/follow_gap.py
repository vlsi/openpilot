import numpy as np

# Time gap to the lead car in s, from the closest to the farthest setting
T_FOLLOW = (1.25, 1.45, 1.8, 2.2, 2.6)
FOLLOW_GAP_MAX = len(T_FOLLOW)
FOLLOW_GAP_DEFAULT = 2


def clip_follow_gap(gap: int) -> int:
  """Return a setting in 1..FOLLOW_GAP_MAX; 0, the value of an unset message field, gives the default."""
  return int(np.clip(gap, 1, FOLLOW_GAP_MAX)) if gap != 0 else FOLLOW_GAP_DEFAULT


def get_T_FOLLOW(gap: int = FOLLOW_GAP_DEFAULT) -> float:
  return T_FOLLOW[clip_follow_gap(gap) - 1]


def get_lead_distance_bars(CP, gap: int) -> int:
  gap = clip_follow_gap(gap)
  return gap if CP.brand == "volkswagen" else min(gap, 3)
