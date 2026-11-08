"""Unit boundary: our code uses mm and degrees, IR-SIM uses metres and radians."""

import math

MM_PER_M = 1000.0


def mm_to_m(length_mm: float) -> float:
    return length_mm / MM_PER_M


def m_to_mm(length_m: float) -> float:
    return length_m * MM_PER_M


def deg_to_rad(angle_deg: float) -> float:
    return math.radians(angle_deg)


def rad_to_deg(angle_rad: float) -> float:
    return math.degrees(angle_rad)
