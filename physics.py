"""
physics.py — wind, vertical flight dynamics, sensor noise, battery.

BUGFIX (design gap): `apply_gravity_correction` aur `apply_sensor_noise` pehle kahin call
nahi hote the, aur gravity wala function sirf ek fake sine-wave 'bobbing' tha. Ab:

  * apply_gravity_correction(drone, dt)  -> drone.move() har 'flying'/'rth' frame call karta
    hai. Real vertical dynamics: gravity vs thrust, altitude PD+I controller,
    battery-voltage-sag se thrust loss, aur vertical turbulence (OU process).
  * apply_sensor_noise(position, sigma)  -> navigation.py (GNSS fix, relative sensing) call
    karta hai. Gaussian noise (pehle uniform).
"""
import math
import random
from ursina import Vec3
from config import (
    GRAVITY, WIND_STRENGTH, SENSOR_NOISE_MAGNITUDE,
    THRUST_TO_WEIGHT, ALT_KP, ALT_KD, ALT_KI, BATTERY_THRUST_SAG, GUST_SIGMA, GUST_TAU,
)


class WindField:
    """Global wind — direction/strength change hoti rehti hai time ke saath."""
    def __init__(self):
        self.angle = random.uniform(0, 360)
        self.strength = random.uniform(0.3, WIND_STRENGTH)
        self.timer = 0

    def update(self, dt, change_interval):
        self.timer += dt
        if self.timer >= change_interval:
            self.timer = 0
            self.angle = random.uniform(0, 360)
            self.strength = random.uniform(0.3, WIND_STRENGTH)

    def get_force(self):
        rad = math.radians(self.angle)
        return Vec3(math.cos(rad), 0, math.sin(rad)) * self.strength


# ---------------------------------------------------------------------------
# Vertical dynamics
# ---------------------------------------------------------------------------
def thrust_factor(battery_percent):
    """Battery voltage sag: discharge hote hote actual thrust girta hai (1.0 -> 1-SAG)."""
    frac = max(0.0, min(100.0, battery_percent)) / 100.0
    return 1.0 - BATTERY_THRUST_SAG * (1.0 - frac)


def apply_gravity_correction(drone, dt):
    """
    Vertical axis: m*az = T - m*g + gust.

    Altitude controller thrust command banata hai:
        a_cmd = g (feed-forward)  +  KP*e  -  KD*vz  +  KI*integral(e)
    Actual thrust 0..(TWR*g) tak clamp hota hai aur battery sag se scale hota hai — to
    controller ka nominal-g feed-forward low battery pe kam padta hai aur integral term use
    compensate karta hai (real hover-thrust mismatch ka standard fix). Vertical gust
    Ornstein-Uhlenbeck process hai.

    drone.velocity.y update hota hai; position integration drone.move() mein hoti hai.
    """
    height_ref = getattr(drone, 'target_flight_height', drone.position.y)
    err = height_ref - drone.position.y

    integ = getattr(drone, 'alt_integral', 0.0)
    integ = max(-1.0, min(1.0, integ + err * dt))      # anti-windup clamp
    drone.alt_integral = integ

    cmd = GRAVITY + ALT_KP * err - ALT_KD * drone.velocity.y + ALT_KI * integ
    max_acc = GRAVITY * THRUST_TO_WEIGHT
    cmd = max(0.0, min(max_acc, cmd))
    thrust_acc = cmd * thrust_factor(getattr(drone, 'battery', 100.0))

    # OU turbulence: gust += (-gust/tau)*dt + sigma*sqrt(2*dt/tau)*N(0,1)
    gust = getattr(drone, 'gust_z', 0.0)
    gust += (-gust / GUST_TAU) * dt + GUST_SIGMA * math.sqrt(2.0 * dt / GUST_TAU) * random.gauss(0.0, 1.0)
    drone.gust_z = gust

    az = thrust_acc - GRAVITY + gust
    drone.velocity.y += az * dt


# ---------------------------------------------------------------------------
# Sensors
# ---------------------------------------------------------------------------
def apply_sensor_noise(position, sigma=None, vertical=False):
    """Measured position = true position + N(0, sigma^2) horizontal noise (GNSS fix /
    relative vision sensing). `vertical=True` pe y mein bhi noise (default: barometer, noise ~0)."""
    s = SENSOR_NOISE_MAGNITUDE if sigma is None else sigma
    noise = Vec3(
        random.gauss(0.0, s),
        random.gauss(0.0, s) if vertical else 0,
        random.gauss(0.0, s),
    )
    return position + noise


def drain_battery(drone, dt, drain_rate):
    # BUGFIX: sirf 'flying' drain hota tha — RTH ke dauraan (jo lamba ho sakta hai) battery
    # freeze rehti thi. Ab RTH mein bhi drain hota hai.
    if drone.state in ('flying', 'rth'):
        drone.battery -= drain_rate * dt
        drone.battery = max(0, drone.battery)  # battery kabhi negative na ho
