import math
import pybullet as p
import pybullet_data
import time

def ackermann_angles(steering_angle, wheelbase, track_width):
    """
    Calculates inner and outer wheel angles based on Ackermann geometry.

    Args:
        steering_angle (float): Driver input angle in radians. Positive = left turn.
        wheelbase (float): Distance between front and rear axles in meters.
        track_width (float): Distance between left and right wheels in meters.

    Returns:
        tuple: (inner_angle, outer_angle) in radians
    """
    if steering_angle == 0:
        return 0.0, 0.0

    # Turning radius from steering angle
    R = wheelbase / math.tan(steering_angle)

    if steering_angle > 0:
        # Left turn: left wheel is inner, right wheel is outer
        inner = math.atan(wheelbase / (R - track_width / 2))
        outer = math.atan(wheelbase / (R + track_width / 2))
    else:
        # Right turn: right wheel is inner, left wheel is outer
        outer = math.atan(wheelbase / (R - track_width / 2))
        inner = math.atan(wheelbase / (R + track_width / 2))

    return inner, outer


# --- Vehicle Parameters ---
WHEELBASE = 0.325   # Distance between front and rear axles (meters)
TRACK_WIDTH = 0.2   # Distance between left and right wheels (meters)

# Joint indices for racecar/racecar.urdf
LEFT_STEERING  = 4  # left_steering_hinge_joint
RIGHT_STEERING = 6  # right_steering_hinge_joint
REAR_LEFT      = 2  # left_rear_wheel_joint
REAR_RIGHT     = 3  # right_rear_wheel_joint
FRONT_LEFT     = 5  # left_front_wheel_joint
FRONT_RIGHT    = 7  # right_front_wheel_joint

# --- PyBullet Setup ---
client = p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

# Load ground plane and robot
plane = p.loadURDF("plane.urdf")
robot = p.loadURDF("racecar/racecar.urdf", basePosition=[0, 0, 0.05])

# Let the robot settle before control starts
for _ in range(100):
    p.stepSimulation()

print("Simulation started. Use W/A/S/D to control. Press Ctrl+C to exit.")

# --- Simulation Loop ---
try:
    while True:
        keys = p.getKeyboardEvents()

        speed = 0.0
        steering = 0.0

        # Forward
        if ord('w') in keys:
            speed = 10.0
        # Backward
        if ord('s') in keys:
            speed = -10.0
        # Left turn
        if ord('a') in keys:
            steering = 0.5
        # Right turn
        if ord('d') in keys:
            steering = -0.5

        # Calculate Ackermann wheel angles
        inner, outer = ackermann_angles(steering, WHEELBASE, TRACK_WIDTH)

        # Apply steering angles to front hinges
        p.setJointMotorControl2(robot, LEFT_STEERING,  controlMode=p.POSITION_CONTROL, targetPosition=inner)
        p.setJointMotorControl2(robot, RIGHT_STEERING, controlMode=p.POSITION_CONTROL, targetPosition=outer)

        # Apply velocity to all wheels
        p.setJointMotorControl2(robot, REAR_LEFT,   controlMode=p.VELOCITY_CONTROL, targetVelocity=speed)
        p.setJointMotorControl2(robot, REAR_RIGHT,  controlMode=p.VELOCITY_CONTROL, targetVelocity=speed)
        p.setJointMotorControl2(robot, FRONT_LEFT,  controlMode=p.VELOCITY_CONTROL, targetVelocity=speed)
        p.setJointMotorControl2(robot, FRONT_RIGHT, controlMode=p.VELOCITY_CONTROL, targetVelocity=speed)

        p.stepSimulation()
        time.sleep(1 / 240)

except KeyboardInterrupt:
    print("Simulation stopped by user.")

finally:
    p.disconnect()
    print("PyBullet disconnected.")