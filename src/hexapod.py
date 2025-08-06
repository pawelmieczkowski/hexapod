import time
from vector import Vector2
from leg import Leg
from gait import WalkGait, State
from servo_driver import ServoDriver
from ik import leg_inverse_kinematics

class Hexapod:
    def __init__(self):
        self.legs = [Leg(i, mount_angle=60 * i) for i in range(6)]
        self.gait = WalkGait(self.legs)
        self.servo_driver = ServoDriver()

        # Map servo indices for 18 servos (3 per leg)
        self.servo_map = {i: (i//3)*3 + (i % 3) for i in range(18)}

        self.state = State.SITTING

    def stand_up(self):
        self.gait.stand_up()
        self.state = State.STANDING
        self.apply_servo_positions()

    def sit_down(self):
        self.gait.sit_down()
        self.state = State.SITTING
        self.apply_servo_positions()

    def update(self, direction: Vector2, rotation: float):
        self.gait.update_inputs(direction, rotation)
        self.gait.walk_cycle()
        self.gait.update_current_positions()
        self.apply_servo_positions()

    def apply_servo_positions(self):
        for i, leg in enumerate(self.legs):
            base_servo_idx = i * 3
            x, y, z = leg.target_position.x, leg.target_position.y, leg.target_position.z

            coxa_angle, femur_angle, tibia_angle = leg_inverse_kinematics(
                x, y, z,
                coxa_length=32.0,
                femur_length=90.0,
                tibia_length=148.0
            )

            servo_angles = [coxa_angle, femur_angle, tibia_angle]
            for j in range(3):
                self.servo_driver.set_servo_angle(base_servo_idx + j, servo_angles[j])

    def shutdown(self):
        self.servo_driver.deactivate_all()
        self.servo_driver.cleanup()


# Example usage
if __name__ == "__main__":
    hexapod = Hexapod()
    try:
        hexapod.stand_up()
        while True:
            # TODO provide direction and rotation from remote
            hexapod.update(direction, rotation)
            time.sleep(0.02)
    except KeyboardInterrupt:
        print("Shutting down")
    finally:
        hexapod.shutdown()
