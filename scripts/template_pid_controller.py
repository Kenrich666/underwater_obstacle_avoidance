#!/usr/bin/env python3
# Copyright (c) 2016-2019 The UUV Simulator Authors.
# Template integration modifications (c) 2026 kenrich.
# Licensed under the Apache License, Version 2.0; see licenses/Apache-2.0.txt.

"""Reuse upstream PID with vertical references enabled, without patching UUV."""

import numpy as np
import rospy
import scipy.misc
from scipy.special import factorial

# The pinned upstream Bezier module imports this removed SciPy symbol.
# This alias exists only in this node's process; no dependency files are changed.
if not hasattr(scipy.misc, "factorial"):
    scipy.misc.factorial = factorial

from uuv_control_interfaces import DPPIDControllerBase


class TemplatePIDController(DPPIDControllerBase):
    _LABEL = "PID"

    def __init__(self):
        self._tau = np.zeros(6)
        # Official DPControllerBase exposes planner_full_dof as its third arg.
        # The existing EROAS-derived implementation accepts the same signature.
        super().__init__(False, None, True)
        self._is_init = True

    def update_controller(self):
        if not self._is_init:
            return False
        self._tau = self.update_pid()
        self.publish_control_wrench(self._tau)
        return True


if __name__ == "__main__":
    rospy.init_node("rov_pid_controller")
    try:
        controller = TemplatePIDController()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
