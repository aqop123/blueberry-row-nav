"""Print compact navigation diagnostics to the launch terminal.

The navigation and perception nodes publish their payloads at the control
rate.  Printing every message floods the terminal, so this node:

* prints a compact one-line summary instead of the full JSON payload;
* throttles periodic output to one line per topic per ``log_period_sec``
  (3 s by default);
* only prints periodically while a goal is actually executing, while still
  reporting state/reason transitions (goal completion, safety stops, ...).
"""

import json
import math

from rclpy.node import Node
from std_msgs.msg import String

DEFAULT_LOG_PERIOD_SEC = 3.0  # 打印日志频率

# IDLE and SAFETY_STOP are terminal until a new goal is accepted.  Their
# transitions are logged once, but they must not produce endless periodic
# lines while the robot sits still.
PERIODIC_STATES = frozenset({
    'GOAL_CHECK',
    'AXIS_SWITCH',
    'ALIGN_CENTERLINE',
    'SHIFT_Y',
    'MOVE_X',
    'FINAL_YAW',
})


def _finite(value):
    return isinstance(value, (int, float)) and math.isfinite(value)


def _fmt(value, digits=2):
    if _finite(value):
        return f'{value:.{digits}f}'
    if isinstance(value, (int, float)):
        return 'inf' if value > 0 else '-inf'
    return '-'


def _goal_text(goal):
    if not isinstance(goal, dict):
        return '-'
    return '({}, {}, {})'.format(
        _fmt(goal.get('x')), _fmt(goal.get('y')), _fmt(goal.get('yaw')))


def _cmd_text(cmd):
    if not isinstance(cmd, dict):
        return '-'
    return '({}, {}, {})'.format(
        _fmt(cmd.get('vx'), 3), _fmt(cmd.get('vy'), 3),
        _fmt(cmd.get('wz'), 3))


def _errors_text(errors):
    if not isinstance(errors, dict):
        return None
    return '({}, {}, {})'.format(
        _fmt(errors.get('ex'), 3), _fmt(errors.get('ey'), 3),
        _fmt(errors.get('eyaw'), 3))


def _mark(value):
    return 'Y' if value else 'N'


def format_state(data):
    """Return a one-line summary of a ``/navigation/state`` payload."""
    parts = [
        f"state={data.get('state', '-')}",
        f"reason={data.get('reason') or '-'}",
        f"seq={data.get('goal_seq', '-')}",
        f"axis={data.get('active_axis') or '-'}",
        f"phase={data.get('pending_phase') or '-'}",
        f"goal={_goal_text(data.get('goal'))}",
        f"cmd={_cmd_text(data.get('cmd'))}",
    ]
    errors = _errors_text(data.get('errors'))
    if errors is not None:
        parts.append(f'err={errors}')
    feedback = _cmd_text(data.get('feedback'))
    if feedback != '-':
        parts.append(f'fb={feedback}')
    if data.get('state') == 'AXIS_SWITCH':
        parts.append(
            'switch={}/{}/{}'.format(
                _fmt(data.get('axis_switch_elapsed'), 2),
                data.get('axis_switch_confirm', '-'),
                _mark(data.get('axis_switch_trusted'))))
    perception = data.get('perception')
    if isinstance(perception, dict):
        parts.append(f"d_C={_fmt(perception.get('d_C'), 3)}")
        parts.append(
            f"heading={_fmt(perception.get('heading_error'), 3)}")
    return ' '.join(parts)


def format_observation(data):
    """Return a one-line summary of a ``/row/observation`` payload."""
    envelope = data.get('envelope')
    if not isinstance(envelope, dict):
        envelope = {}
    return (
        f"code={data.get('percep_code', '-')} "
        f"valid=L{_mark(data.get('left_valid'))}"
        f"R{_mark(data.get('right_valid'))}"
        f"C{_mark(data.get('centerline_valid'))} "
        f"d_C={_fmt(data.get('d_C'), 3)} "
        f"heading={_fmt(data.get('heading_error'), 3)} "
        f"width={_fmt(data.get('corridor_width'))} "
        f"conf={_fmt(data.get('confidence'))} "
        f"inliers={data.get('left_inliers', '-')}/"
        f"{data.get('right_inliers', '-')} "
        f"clear(F/R/L/S)={_fmt(envelope.get('front'))}/"
        f"{_fmt(envelope.get('rear'))}/"
        f"{_fmt(envelope.get('left_clear'))}/"
        f"{_fmt(envelope.get('right_clear'))} "
        f"rot={_fmt(envelope.get('rot_min'))}/"
        f"{_fmt(envelope.get('rot_radius'))}"
    )


def parse_payload(text):
    """Parse a JSON object, returning ``None`` for malformed payloads."""
    try:
        data = json.loads(text)
    except (json.JSONDecodeError, TypeError):
        return None
    return data if isinstance(data, dict) else None


def short_raw(text, limit=240):
    """Collapse a malformed payload into one bounded line."""
    return ' '.join(str(text).split())[:limit]


class TopicThrottle:
    """Per-topic rate limiter with an explicit reset for important events."""

    def __init__(self, period_sec):
        self.period_ns = int(max(float(period_sec), 0.1) * 1e9)
        self.next_ns = {}

    def allow(self, key, now_ns):
        if now_ns < self.next_ns.get(key, 0):
            return False
        self.next_ns[key] = now_ns + self.period_ns
        return True

    def reset(self, key):
        self.next_ns[key] = 0


class SimDiagnostics(Node):
    def __init__(self):
        super().__init__('sim_diagnostics')
        self.declare_parameter('log_period_sec', DEFAULT_LOG_PERIOD_SEC)
        self.declare_parameter('only_when_active', True)
        self.only_when_active = bool(
            self.get_parameter('only_when_active').value)
        self.throttle = TopicThrottle(
            self.get_parameter('log_period_sec').value)

        self.create_subscription(String, '/navigation/state', self.on_state, 10)
        self.create_subscription(
            String, '/row/observation', self.on_observation, 10)

        self.active = False
        self.last_state_key = None

    def _log(self, key, label, text):
        now_ns = self.get_clock().now().nanoseconds
        if self.throttle.allow(key, now_ns):
            self.get_logger().info(f'[{label}] {text}')

    def on_state(self, msg):
        data = parse_payload(msg.data)
        if data is None:
            self._log('state', 'nav', short_raw(msg.data))
            return

        state = data.get('state')
        key = (state, data.get('reason'))
        changed = key != self.last_state_key
        if changed:
            self.last_state_key = key
            self.throttle.reset('state')
        self.active = state in PERIODIC_STATES

        if changed or not self.only_when_active or self.active:
            self._log('state', 'nav', format_state(data))

    def on_observation(self, msg):
        if self.only_when_active and not self.active:
            return
        data = parse_payload(msg.data)
        if data is None:
            self._log('observation', 'row', short_raw(msg.data))
            return
        self._log('observation', 'row', format_observation(data))


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = SimDiagnostics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
