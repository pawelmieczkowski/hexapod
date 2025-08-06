import math


def leg_inverse_kinematics(x, y, z, coxa_length, femur_length, tibia_length):
    coxa_angle = math.degrees(math.atan2(y, x))

    # Distance from coxa joint to foot projection in XY plane
    horizontal_dist = math.sqrt(x ** 2 + y ** 2) - coxa_length
    vertical_dist = z

    femur_to_foot_distance = math.sqrt(horizontal_dist ** 2 + vertical_dist ** 2)

    max_reach = femur_length + tibia_length
    if femur_to_foot_distance > max_reach:
        scale = max_reach / femur_to_foot_distance
        horizontal_dist *= scale
        vertical_dist *= scale
        femur_to_foot_distance = max_reach

    try:
        alpha = math.acos(
            (femur_length ** 2 + femur_to_foot_distance ** 2 - tibia_length ** 2) / (2 * femur_length * femur_to_foot_distance)
        )
        beta = math.acos(
            (femur_length ** 2 + tibia_length ** 2 - femur_to_foot_distance ** 2) / (2 * femur_length * tibia_length)
        )
    except ValueError:
        def clamp(val, min_val, max_val):
            return max(min_val, min(val, max_val))

        alpha = math.acos(clamp(
            (femur_length ** 2 + femur_to_foot_distance ** 2 - tibia_length ** 2) / (2 * femur_length * femur_to_foot_distance),
            -1.0, 1.0
        ))
        beta = math.acos(clamp(
            (femur_length ** 2 + tibia_length ** 2 - femur_to_foot_distance ** 2) / (2 * femur_length * tibia_length),
            -1.0, 1.0
        ))

    femur_angle = math.degrees(math.atan2(vertical_dist, horizontal_dist) + alpha)
    tibia_angle = math.degrees(math.pi - beta)

    coxa_angle = max(0, min(180, coxa_angle))
    femur_angle = max(0, min(180, femur_angle))
    tibia_angle = max(0, min(180, tibia_angle))

    return coxa_angle, femur_angle, tibia_angle
