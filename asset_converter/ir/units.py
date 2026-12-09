"""SI <-> degree helpers. The IR stores SI (rad); degrees only at output."""

import math

from asset_converter.validation import check_number


def rad_to_deg(value):
    return math.degrees(check_number(value))


def deg_to_rad(value):
    return math.radians(check_number(value))


def per_rad_to_per_deg(value):
    """SI quantity per rad -> per degree (multiply by pi/180)."""
    return check_number(value) * math.pi / 180.0


def per_deg_to_per_rad(value):
    """Per degree -> SI quantity per rad (multiply by 180/pi)."""
    return check_number(value) * 180.0 / math.pi
