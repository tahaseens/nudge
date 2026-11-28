"""Lightweight UGV adapter. Importing it never opens a window or requires ROS."""

from .simulator import Simulator

__all__ = ["Simulator"]
