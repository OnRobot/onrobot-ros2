"""RG2-FT fingertip opening and physical CAD joint coordinates, in SI units.

The standalone controller's endpoint-normalized width is a different coordinate.
Convert through its physical joint rather than scaling either width by eye.
"""
import math

# From both CAD pivots, distal pins and fingertip surfaces. Checked against
# the complete URDF meshes by test_motion_coordinates.py.
OPEN_PHASE = 1.222663089114635
GAP_OFFSET = -.003800100329432246
GAP_RADIUS = .1099995685702065
JOINT_UPPER = 1.1881
# Solver constraint settling can cross an authored limit slightly. Keep the
# measured value; allow 0.001 rad (under 0.11 mm in width), never larger errors.
SIMULATION_JOINT_TOLERANCE = .001
MAXIMUM_ANGULAR_VELOCITY = math.radians(67.4)


class Rg2FtCoordinates:
    model = 'rg2ft'
    joint_upper_rad = JOINT_UPPER
    minimum_native_width_m = 0.
    maximum_native_width_m = .100

    @staticmethod
    def aperture(q):
        if not math.isfinite(q):
            raise ValueError('Joint position must be finite')
        return GAP_OFFSET + GAP_RADIUS * math.sin(OPEN_PHASE - q)

    @staticmethod
    def jacobian(q):
        return -GAP_RADIUS * math.cos(OPEN_PHASE - q)

    @staticmethod
    def angle(width):
        if not math.isfinite(width) or not 0 <= width <= .100:
            raise ValueError('Native width must be 0-0.100 m')
        return min(JOINT_UPPER, max(0.,
            OPEN_PHASE - math.asin((width - GAP_OFFSET) / GAP_RADIUS)))

    @staticmethod
    def joint_velocity(mechanism_rate, q):
        """Convert mechanism angular speed at the current CAD position."""
        width = Rg2FtCoordinates.aperture(q)
        mechanism_angle = math.asin((width + .005) / .110)
        return mechanism_rate * .110 * math.cos(mechanism_angle) / Rg2FtCoordinates.jacobian(q)
