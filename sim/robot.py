"""
M10 step 2: differential-drive robot model (continuous motion).

Pose: x, y in metres, theta (heading) in radians, measured counter-clockwise
from the +x axis. The planner gives (v, omega) commands; the robot follows
them within its speed and acceleration limits, like the real robot.
"""
import math
from dataclasses import dataclass


@dataclass
class RobotConfig:
    wheel_radius: float = 0.0325   # m (65 mm wheels)
    track_width: float = 0.13      # m, distance between the two wheels
    radius: float = 0.10           # m, body circle used for collisions
    max_v: float = 0.25            # m/s   (NFR1)
    max_omega: float = 2.0         # rad/s
    max_accel: float = 0.5         # m/s^2
    max_alpha: float = 3.0         # rad/s^2 (angular acceleration)


def wrap_angle(a):
    """Keep an angle inside (-pi, pi]."""
    a = math.atan2(math.sin(a), math.cos(a))
    return math.pi if a == -math.pi else a


def clamp(value, low, high):
    return max(low, min(high, value))


class DiffDriveRobot:
    def __init__(self, x=0.0, y=0.0, theta=0.0, config=None, robot_id=0):
        self.cfg = config or RobotConfig()
        self.id = robot_id
        self.x = x
        self.y = y
        self.theta = wrap_angle(theta)
        self.v = 0.0       # current linear speed (m/s)
        self.omega = 0.0   # current angular speed (rad/s)

    @property
    def pose(self):
        return (self.x, self.y, self.theta)

    def step(self, v_cmd, omega_cmd, dt):
        """Advance the robot by dt seconds while following (v_cmd, omega_cmd)."""
        if dt <= 0:
            raise ValueError("dt must be > 0")
        c = self.cfg
        # 1) Limit the commanded speeds to what the robot can do.
        v_cmd = clamp(v_cmd, -c.max_v, c.max_v)
        omega_cmd = clamp(omega_cmd, -c.max_omega, c.max_omega)
        # 2) Speed can only change gradually (acceleration limits).
        dv = clamp(v_cmd - self.v, -c.max_accel * dt, c.max_accel * dt)
        dw = clamp(omega_cmd - self.omega, -c.max_alpha * dt, c.max_alpha * dt)
        self.v += dv
        self.omega += dw
        # 3) Move: use the heading in the middle of the step (midpoint rule).
        mid_theta = self.theta + self.omega * dt / 2
        self.x += self.v * math.cos(mid_theta) * dt
        self.y += self.v * math.sin(mid_theta) * dt
        self.theta = wrap_angle(self.theta + self.omega * dt)

    # --- conversions between body speeds and wheel speeds ---
    def wheel_speeds(self, v, omega):
        """(v, omega) -> (left, right) wheel angular speeds in rad/s."""
        half = self.cfg.track_width / 2
        r = self.cfg.wheel_radius
        return ((v - omega * half) / r, (v + omega * half) / r)

    def body_speeds(self, w_left, w_right):
        """(left, right) wheel rad/s -> (v, omega)."""
        r = self.cfg.wheel_radius
        v = r * (w_left + w_right) / 2
        omega = r * (w_right - w_left) / self.cfg.track_width
        return (v, omega)


if __name__ == "__main__":
    robot = DiffDriveRobot()
    dt = 0.02  # 50 Hz, same as the real robot's control loop
    for i in range(1, 151):  # 3 seconds
        robot.step(0.2, 0.5, dt)
        if i % 25 == 0:
            x, y, th = robot.pose
            print(f"t={i*dt:4.1f}s  x={x:6.3f} m  y={y:6.3f} m  "
                  f"theta={math.degrees(th):6.1f} deg  v={robot.v:.2f}  w={robot.omega:.2f}")
