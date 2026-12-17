import math

import pytest

from blueberry_greenhouse_navigation.aisle.state_machine import (
    ALIGN,
    CORRECT_Y,
    DEGRADED,
    FAILED,
    INVALID,
    MOVE_X,
    SETTLING,
    SUCCEEDED,
    VALID,
    AisleParams,
    AisleStateMachine,
    SegmentSpec,
)


def run(machine, pose, feedback, loc_state=VALID, heading=True,
        dt=0.05, max_cycles=4000):
    states = []
    commands = []
    x, y, psi = pose
    vx, vy, wz = feedback
    output = None
    for _ in range(max_cycles):
        output = machine.update(dt, (x, y, psi), (vx, vy, wz),
                                loc_state, heading)
        states.append(output.state)
        commands.append((output.vx, output.vy, output.wz))
        vx, vy, wz = output.vx, output.vy, output.wz
        x += (vx * math.cos(psi) - vy * math.sin(psi)) * dt
        y += (vx * math.sin(psi) + vy * math.cos(psi)) * dt
        psi = math.atan2(math.sin(psi + wz * dt),
                         math.cos(psi + wz * dt))
        if output.finished:
            break
    return output, states, commands, (x, y, psi)


def straight_segment(start=(0.0, 0.0), goal=(0.0, 10.0),
                     heading=math.pi / 2.0):
    return SegmentSpec(
        segment_id='test', start_x=start[0], start_y=start[1],
        goal_x=goal[0], goal_y=goal[1], target_heading=heading,
        expected_length=math.hypot(goal[0] - start[0],
                                   goal[1] - start[1]))


def test_straight_segment_succeeds():
    machine = AisleStateMachine(AisleParams())
    machine.start(straight_segment())
    output, states, commands, final = run(
        machine, (0.0, 0.0, math.pi / 2.0), (0.0, 0.0, 0.0))
    assert output.finished and output.success
    assert output.state == SUCCEEDED
    assert final[0] == pytest.approx(0.0, abs=0.05)
    assert final[1] == pytest.approx(10.0, abs=0.10)
    assert MOVE_X in states
    assert ALIGN in states


def test_every_command_is_single_axis():
    machine = AisleStateMachine(AisleParams())
    machine.start(straight_segment())
    _, _, commands, _ = run(
        machine, (0.25, 0.0, math.pi / 2.0), (0.0, 0.0, 0.0))
    for command in commands:
        moving = [abs(value) > 1e-9 for value in command]
        assert sum(moving) <= 1


def test_reverse_direction_turns_in_place_then_drives_forward():
    machine = AisleStateMachine(AisleParams())
    machine.start(straight_segment(start=(0.0, 10.0), goal=(0.0, 0.0),
                                   heading=-math.pi / 2.0))
    # Robot initially faces the opposite direction: must turn ~180 degrees.
    output, states, commands, final = run(
        machine, (0.0, 10.0, math.pi / 2.0), (0.0, 0.0, 0.0))
    assert any(abs(command[2]) > 1e-9 for command in commands)
    assert all(command[0] >= 0.0 for command in commands)
    assert output.success
    assert final[1] == pytest.approx(0.0, abs=0.15)
    assert abs(final[2]) == pytest.approx(math.pi / 2.0, abs=0.05)


def test_lateral_offset_triggers_correction_and_recheck():
    machine = AisleStateMachine(AisleParams())
    machine.start(straight_segment(start=(0.0, 0.0), goal=(10.0, 0.0),
                                   heading=0.0))
    # Aligned with the path but 0.25 m to the left.
    output, states, commands, final = run(
        machine, (0.0, 0.25, 0.0), (0.0, 0.0, 0.0))
    assert output.finished and output.success
    assert CORRECT_Y in states
    # After the lateral correction the heading must be re-aligned before
    # resuming MOVE_X: the state sequence contains ALIGN after CORRECT_Y.
    first_correct = states.index(CORRECT_Y)
    assert ALIGN in states[first_correct:]
    assert final[1] == pytest.approx(0.0, abs=0.05)


def test_align_only_reaches_target_heading():
    segment = SegmentSpec(
        segment_id='align', start_x=0.0, start_y=0.0, goal_x=0.0, goal_y=0.0,
        target_heading=math.pi / 2.0, expected_length=0.0)
    machine = AisleStateMachine(AisleParams())
    machine.start(segment, align_only=True)
    output, _, commands, final = run(
        machine, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert output.success
    assert final[2] == pytest.approx(math.pi / 2.0, abs=0.04)
    for command in commands:
        assert abs(command[0]) < 1e-9
        assert abs(command[1]) < 1e-9


def test_invalid_localization_blocks_start():
    machine = AisleStateMachine(AisleParams())
    machine.start(straight_segment())
    output, _, _, _ = run(
        machine, (0.0, 0.0, math.pi / 2.0), (0.0, 0.0, 0.0),
        loc_state=INVALID)
    assert output.finished and not output.success
    assert output.state == FAILED


def test_heading_not_initialized_blocks_start():
    machine = AisleStateMachine(AisleParams())
    machine.start(straight_segment())
    output, _, _, _ = run(
        machine, (0.0, 0.0, math.pi / 2.0), (0.0, 0.0, 0.0),
        heading=False)
    assert output.finished and not output.success


def test_localization_loss_mid_segment_stops():
    machine = AisleStateMachine(AisleParams())
    machine.start(straight_segment())
    output = None
    x, y, psi = 0.0, 0.0, math.pi / 2.0
    vx = vy = wz = 0.0
    for cycle in range(4000):
        loc_state = VALID if cycle < 80 else INVALID
        output = machine.update(0.05, (x, y, psi), (vx, vy, wz),
                                loc_state, True)
        vx, vy, wz = output.vx, output.vy, output.wz
        x += (vx * math.cos(psi) - vy * math.sin(psi)) * 0.05
        y += (vx * math.sin(psi) + vy * math.cos(psi)) * 0.05
        psi += wz * 0.05
        if output.finished:
            break
    assert output.finished and not output.success
    assert output.vx == 0.0 and output.vy == 0.0 and output.wz == 0.0


def test_settling_enters_and_ramps_command():
    machine = AisleStateMachine(AisleParams())
    machine.start(straight_segment(start=(0.0, 0.0), goal=(0.0, 2.0),
                                   heading=math.pi / 2.0))
    output, states, commands, _ = run(
        machine, (0.0, 0.0, math.pi / 2.0), (0.0, 0.0, 0.0))
    assert output.success
    assert SETTLING in states
    params = AisleParams()
    max_step = params.acc_limit * 0.05 + 1e-9
    first_settling = states.index(SETTLING)
    for index in range(max(1, first_settling), len(commands)):
        previous = commands[index - 1]
        current = commands[index]
        assert abs(current[0] - previous[0]) <= max_step
        assert abs(current[1] - previous[1]) <= max_step
        assert abs(current[2] - previous[2]) <= max_step


def test_degraded_localization_caps_speed():
    machine = AisleStateMachine(AisleParams())
    machine.start(straight_segment(start=(0.0, 0.0), goal=(0.0, 10.0),
                                   heading=math.pi / 2.0))
    output, states, commands, _ = run(
        machine, (0.0, 0.0, math.pi / 2.0), (0.0, 0.0, 0.0),
        loc_state=DEGRADED)
    assert output.success
    params = AisleParams()
    scale = params.degraded_speed_scale
    caps = (params.vx_max * scale, params.vy_max * scale,
            params.wz_max * scale)
    for command in commands:
        for value, cap in zip(command, caps):
            assert abs(value) <= cap + 1e-9


def test_lateral_correction_limit_is_enforced():
    machine = AisleStateMachine(AisleParams())
    machine.start(straight_segment(start=(0.0, 0.0), goal=(0.0, 10.0),
                                   heading=math.pi / 2.0))
    machine.state = MOVE_X
    machine._corrections = AisleParams().max_lateral_corrections
    output = machine.update(0.05, (0.25, 0.0, math.pi / 2.0),
                            (0.0, 0.0, 0.0), VALID, True)
    assert output.finished and not output.success
    assert output.state == FAILED
    assert 'lateral' in output.message
