"""Simulation parameters for the wrist and bilateral lead-screw wheel retrofit.

These parts are additions to the ZIP-derived BR. Dimensions and effort
limits are provisional. Both the URDF exporter and MJCF use these values.
"""

import math

WRIST_LIMIT_RAD = math.pi
WRIST_MASS_KG = 0.15
WRIST_EFFORT_NM = 25.0
SCREW_X_M = 0.0
SCREW_HALF_TRACK_M = 0.17
SCREW_RETRACTED_Z_M = 0.22
SCREW_TRAVEL_M = 0.70
SCREW_EFFORT_N = 500.0
SCREW_CARRIAGE_MASS_KG = 0.25
AUX_WHEEL_RADIUS_M = 0.10
AUX_WHEEL_WIDTH_M = 0.057
AUX_WHEEL_MASS_KG = 0.55
AUX_WHEEL_EFFORT_NM = 20.0
