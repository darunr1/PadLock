"""Axis conversions for a level vehicle with a fixed downward camera."""

from math import cos, sin


def enu_to_ned(east, north, up):
    return north, east, -up


def flu_to_frd(forward, left, up):
    return forward, -left, -up


def optical_to_ned(right, down_image, depth, yaw):
    """Camera top is vehicle forward. Yaw is clockwise from north in radians."""
    forward, right, down = flu_to_frd(-down_image, -right, -depth)
    return (
        forward * cos(yaw) - right * sin(yaw),
        forward * sin(yaw) + right * cos(yaw),
        down,
    )
