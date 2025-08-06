from typing import List
from vector import Vector3

class Leg:
    def __init__(self, leg_id: int, mount_angle: float):
        self.leg_id = leg_id
        self.mount_angle = mount_angle
        self.lifted = False
        self.cur_position = Vector3(0.0, 0.0, 0.0)
        self.target_position = Vector3(0.0, 0.0, 0.0)
        self.point_on_path: List[Vector3] = []

    def update_current_position(self, position: Vector3):
        self.cur_position = position

    def __repr__(self):
        return (f"Leg(id={self.leg_id}, lifted={self.lifted}, "
                f"cur_pos={self.cur_position}, target_pos={self.target_position})")
