import robot


def target_rpm(distance_cm: int) -> int:
    rpm = 0
    for step in range(3):
        rpm = rpm - 40
    if distance_cm < 1000:
        return rpm
    return 0


def main() -> None:
    sample = robot.radar_scan(robot.RADAR_DEFAULT_ADDRESS, 30)
    assert sample.result == robot.OK and sample.detected
    assert sample.distance_cm == 725 and sample.bearing_degrees == -17
    robot.sleep_ms(30)
    result = robot.motor_set_rpm(robot.MOTOR_DEFAULT_ADDRESS, target_rpm(sample.distance_cm))
    assert result == robot.OK
    feedback = robot.motor_read_feedback(robot.MOTOR_DEFAULT_ADDRESS)
    assert feedback.result == robot.OK and feedback.measured_rpm == -90
