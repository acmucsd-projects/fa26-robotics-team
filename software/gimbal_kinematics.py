"""Convert full-frame camera pixels to relative gimbal pointing angles."""

import math


class GimbalKinematics:
    """Pinhole camera with centered principal point and negligible distortion."""

    def __init__(self, horizontal_fov_deg, vertical_fov_deg):
        self.horizontal_half_fov_tan = self._half_fov_tan(horizontal_fov_deg)
        self.vertical_half_fov_tan = (
            None if vertical_fov_deg is None else self._half_fov_tan(vertical_fov_deg)
        )

    @staticmethod
    def _half_fov_tan(fov_deg):
        if not 0.0 < fov_deg < 180.0:
            raise ValueError("Camera field of view must be between 0 and 180 degrees.")
        return math.tan(math.radians(fov_deg / 2.0))

    def angles_for_pixel(self, center, width, height):
        """Return (yaw, pitch) in degrees, positive right and up."""
        if width <= 0 or height <= 0:
            raise ValueError("Frame dimensions must be positive.")

        cx, cy = width / 2.0, height / 2.0
        fx = cx / self.horizontal_half_fov_tan
        # With only the horizontal FOV, assume square pixels.
        fy = fx if self.vertical_half_fov_tan is None else cy / self.vertical_half_fov_tan

        u, v = center
        x = (u - cx) / fx
        y = (cy - v) / fy
        yaw = math.atan2(x, 1.0)
        pitch = math.atan2(y, math.hypot(x, 1.0))
        return (math.degrees(yaw), math.degrees(pitch))

    @staticmethod
    def _rotate(ray, yaw, pitch, inverse=False):
        # Axes are right, up, forward. Pitch rotates about the yawed right axis.
        a, b = map(math.radians, (yaw, pitch))
        ca, sa, cb, sb = math.cos(a), math.sin(a), math.cos(b), math.sin(b)
        x, y, z = ray
        if inverse:
            x, z = ca*x - sa*z, sa*x + ca*z
            return x, cb*y - sb*z, sb*y + cb*z
        y, z = cb*y + sb*z, -sb*y + cb*z
        return ca*x + sa*z, y, -sa*x + ca*z

    def bearing(self, point, width, height, pose):
        u, v = point
        tx = self.horizontal_half_fov_tan
        ty = self.vertical_half_fov_tan or tx * height / width
        ray = ((2*u/width - 1)*tx, (1 - 2*v/height)*ty, 1)
        x, y, z = self._rotate(ray, *pose)
        return math.degrees(math.atan2(x,z)), math.degrees(math.atan2(y,math.hypot(x,z)))

    def project(self, bearing, width, height, pose):
        ray = self._rotate((0, 0, 1), *bearing)
        x, y, z = self._rotate(ray, *pose, inverse=True)
        if z <= 1e-5:
            return None
        tx = self.horizontal_half_fov_tan
        ty = self.vertical_half_fov_tan or tx * height / width
        return width/2*(1+x/(z*tx)), height/2*(1-y/(z*ty))


def damped_setpoint(goal, measured, rates, horizon, gain=0.65):
    """Absolute joint targets. Brake only for travel toward the goal."""
    result = []
    for axis, (target, angle, rate) in enumerate(zip(goal, measured, rates)):
        error = target - angle
        if axis == 0:
            error = math.remainder(error, 360)
        remaining = max(0, abs(error) - max(0, math.copysign(1, error)*rate*horizon))
        step = gain * remaining if abs(error) > 0.35 else 0
        result.append(angle + math.copysign(step, error))
    return result
