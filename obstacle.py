from ursina import Entity, color
from config import OBSTACLE_POSITION, OBSTACLE_RADIUS, OBSTACLE_AVOID_WEIGHT
from navigation import nav_pos


def create_obstacle():
    """Static obstacle — building/tree jaisa kuch, jisse drones bachte hain."""
    return Entity(
        model='sphere',
        scale=OBSTACLE_RADIUS * 2,
        color=color.rgba(180 / 255, 60 / 255, 60 / 255, 220 / 255),  # BUGFIX: rgba 0-1 floats leta hai
        position=OBSTACLE_POSITION,
    )


def avoid_obstacle(drone, obstacle_pos):
    """
    Agar drone obstacle ke bahut paas hai, to usse door push karta hai.
    Ye velocity mein ek extra 'push' add karta hai — poora replace nahi karta,
    isliye drone ka normal behavior (boids/individual) bhi saath chalta rehta hai.
    """
    # Obstacle ki position known (map) hai; drone ki position uska *belief* hai —
    # GNSS-denied drift hone par avoidance galat jagah se hoti hai (real consequence).
    diff = nav_pos(drone) - obstacle_pos
    dist = diff.length()
    safe_dist = OBSTACLE_RADIUS + 1.5

    if 0 < dist < safe_dist:
        strength = (1 - dist / safe_dist) * OBSTACLE_AVOID_WEIGHT
        push = diff.normalized() * strength
        drone.velocity += push


def deflect_target(target, obstacle_pos):
    """Formation slot obstacle ke andar/bahut paas ho to us slot ko obstacle ki safe-distance
    tak bahar dhakel do — formation obstacle ke around deform hota hai, drone usme ghusta nahi.
    (Pehle formation mode mein sirf ek ad-hoc '+30% velocity' push tha jo obstacle se door nahi
    balki aage ki taraf dhakelta tha.)"""
    diff = target - obstacle_pos
    dist = diff.length()
    safe_dist = OBSTACLE_RADIUS + 1.5
    if dist >= safe_dist:
        return target
    if dist == 0:
        diff = type(target)(1, 0, 0)
        dist = 1
    return obstacle_pos + diff / dist * safe_dist
