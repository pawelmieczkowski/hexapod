import time
from typing import List
from vector import Vector2, Vector3
from leg import Leg
import math


LENGTH_TIBIA = 148.0
GROUND_CLEARANCE_DEFAULT = 40.0
STEP_RADIUS = 60.0
MAX_SPEED = 100.0
LEG_LIFT_DISTANCE = 25.0
LEG_LIFT_INCLINE = 2.0

class State:
    SITTING = 0
    STANDING = 1
    WALKING = 2

def almost_equal(a: float, b: float, tolerance: float) -> bool:
    return abs(a - b) < tolerance

def calculate_path_length(points: List[Vector3]) -> float:
    length = 0.0
    for i in range(1, len(points)):
        diff = points[i] - points[i-1]
        length += diff.magnitude()
    return length

def interpolate_path_by_length(points: List[Vector3], length: float) -> Vector3:
    if not points or length <= 0:
        return points[0] if points else Vector3.zero()

    total_length = calculate_path_length(points)
    if length >= total_length:
        return points[-1]

    accumulated = 0.0
    for i in range(1, len(points)):
        seg = points[i] - points[i-1]
        seg_len = seg.magnitude()
        if accumulated + seg_len >= length:
            ratio = (length - accumulated) / seg_len
            interpolated = points[i-1] + seg * ratio
            return interpolated
        accumulated += seg_len

    return points[-1]

def project_point_to_circle(radius: float, origin: Vector2, direction: Vector2) -> Vector2:
    dir_norm = direction.normalized()
    projected_point = origin + dir_norm * radius
    return projected_point

def find_smallest_value(values: List[float]) -> int:
    if not values:
        return -1
    smallest_index = 0
    smallest_value = values[0]
    for i, val in enumerate(values):
        if val < smallest_value:
            smallest_value = val
            smallest_index = i
    return smallest_index

def find_longest_path(lengths: List[float]) -> int:
    if not lengths:
        return -1
    longest_index = 0
    longest_length = lengths[0]
    for i, val in enumerate(lengths):
        if val > longest_length:
            longest_length = val
            longest_index = i
    return longest_index


class WalkGait:
    def __init__(self, legs: List[Leg]):
        self.legs = legs
        self.leg_lift_distance = LEG_LIFT_DISTANCE
        self.leg_lift_incline = LEG_LIFT_INCLINE
        self.ground_clearance = GROUND_CLEARANCE_DEFAULT
        self.step_radius = STEP_RADIUS
        self.max_speed = MAX_SPEED

        self.state = State.SITTING
        self.direction_input = Vector2.zero()
        self.rotation_input = 0.0

        self.delta_time = 0.0
        self.loop_time_ms = 20  # ms
        self.last_update_time = time.time()

    def update_inputs(self, direction: Vector2, rotation: float):
        self.direction_input = direction
        self.rotation_input = rotation

    def stand_up(self):
        if self.state != State.SITTING:
            return
        start_pos = Vector3(0.0, 0.0, 120.0)
        for leg in self.legs:
            leg.target_position = start_pos
            leg.cur_position = start_pos
            time.sleep(0.25)
        self.state = State.STANDING

    def sit_down(self):
        if self.state == State.SITTING:
            return
        initial_clearance = self.ground_clearance
        self.direction_input = Vector2.zero()
        self.rotation_input = 0.0

        for i in range(int(initial_clearance), -40, -1):
            self.ground_clearance = i
            self.walk_cycle()
            time.sleep(0.01)
        self.state = State.SITTING

    def walk_cycle(self):
        now = time.time()
        self.delta_time = now - self.last_update_time
        self.last_update_time = now
        dt = self.delta_time

        # Scale direction and rotation by delta time
        direction = self.direction_input * dt
        rotation = self.rotation_input * dt

        if direction.magnitude() > 0 or rotation != 0:
            self.state = State.WALKING
        else:
            self.state = State.STANDING

        if all(not leg.lifted for leg in self.legs) and self.state == State.WALKING:
            self.set_leg_state_at_walk_init()

        for leg in self.legs:
            target = self.calc_target(leg, direction, rotation)
            self.calc_leg_path(leg, target)

        interpolated_targets = [Vector3() for _ in self.legs]
        self.calc_interpolated_target(interpolated_targets)

        self.set_leg_state_at_target_reach(interpolated_targets)

        for leg, target in zip(self.legs, interpolated_targets):
            leg.target_position = target

    def set_leg_state_at_walk_init(self):
        possible_step_length = [0.0]*len(self.legs)
        for i, leg in enumerate(self.legs):
            leg.lifted = False
            target = self.calc_target(leg, self.direction_input, self.rotation_input)
            self.calc_leg_path(leg, target)
            possible_step_length[i] = calculate_path_length(leg.point_on_path)

        index_of_shortest_path = find_smallest_value(possible_step_length)

        # legs grouped (0,2,4) and (1,3,5)
        if index_of_shortest_path % 2 == 0:
            for i in range(6):
                self.legs[i].lifted = (i % 2 == 1)
        else:
            for i in range(6):
                self.legs[i].lifted = (i % 2 == 0)

    def set_leg_state_at_target_reach(self, interpolated_targets: List[Vector3]):
        threshold = (self.direction_input.magnitude() + abs(self.rotation_input)) / 2.0

        threshold = max(0.1, min(threshold, 1.5))

        path_lengths = [calculate_path_length(leg.point_on_path) for leg in self.legs]
        index_of_longest_path = find_longest_path(path_lengths)

        if index_of_longest_path == -1:
            return

        for i, leg in enumerate(self.legs):
            if leg.lifted:
                if almost_equal(interpolated_targets[i].z, 0.0, threshold):
                    if index_of_longest_path % 2 == 0:
                        for j in range(6):
                            self.legs[j].lifted = (j % 2 == 1)
                    else:
                        for j in range(6):
                            self.legs[j].lifted = (j % 2 == 0)
                    break

    def calc_target(self, leg: Leg, direction: Vector2, rotation: float) -> Vector3:
        leg_angle_rad = math.radians(leg.mount_angle)
        rot_vec = Vector2(math.cos(leg_angle_rad), math.sin(leg_angle_rad))
        pos_x = direction.x + rot_vec.x * rotation
        pos_y = direction.y + rot_vec.y * rotation

        length = math.sqrt(pos_x ** 2 + pos_y ** 2)
        max_length = 100.0
        if length > max_length:
            pos_x = (pos_x / length) * max_length
            pos_y = (pos_y / length) * max_length

        z = self.ground_clearance if not leg.lifted else self.ground_clearance + self.leg_lift_distance

        return Vector3(pos_x, pos_y, z)

    def calc_leg_path(self, leg: Leg, target: Vector3):
        mid_z = max(self.ground_clearance + self.leg_lift_distance, target.z + 10.0)
        leg.point_on_path = [
            leg.cur_position,
            Vector3((leg.cur_position.x + target.x) / 2.0, (leg.cur_position.y + target.y) / 2.0, mid_z),
            target
        ]

    def calc_interpolated_target(self, interpolated_targets: List[Vector3]):
        for i, leg in enumerate(self.legs):
            path = leg.point_on_path
            if not path:
                interpolated_targets[i] = leg.cur_position
                continue
            path_length = calculate_path_length(path)
            interpolated_targets[i] = interpolate_path_by_length(path, path_length * 0.5)

    def update_current_positions(self):
        for leg in self.legs:
            leg.cur_position = leg.target_position

