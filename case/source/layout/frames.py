"""4 x 4 frames of the key layout: a move, and a turn about one axis by degrees (right-handed), for well.py and
thumbs.py.
"""

import math

import numpy as np


def shift(x, y, z):
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M


def turn_x(degrees):
    a = math.radians(degrees)
    M = np.eye(4)
    M[1:3, 1:3] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
    return M


def turn_y(degrees):
    a = math.radians(degrees)
    M = np.eye(4)
    M[0, 0] = M[2, 2] = math.cos(a)
    M[0, 2], M[2, 0] = math.sin(a), -math.sin(a)
    return M


def turn_z(degrees):
    a = math.radians(degrees)
    M = np.eye(4)
    M[:2, :2] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
    return M
