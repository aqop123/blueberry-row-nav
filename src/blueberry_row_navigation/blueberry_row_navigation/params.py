"""Parameters owned by the orchestration node and aggregation of all packages."""

from blueberry_row_navigation.controller.params import PARAM_SPECS as CONTROLLER_SPECS
from blueberry_row_navigation.goal_check.params import PARAM_SPECS as GOAL_SPECS
from blueberry_row_navigation.common.params import PARAM_SPECS as COMMON_SPECS
from blueberry_row_navigation.common.params import declare_parameters
from blueberry_row_navigation.odom.params import PARAM_SPECS as ODOM_SPECS
from blueberry_row_navigation.perception.params import PARAM_SPECS as PERCEPTION_SPECS

PARAM_SPECS = {
    'feedback_vel_topic': ('/feedback_vel', str),
    'feedback_vel_stamped_topic': ('/feedback_vel_stamped', str),
    'control_rate': (20.0, float),
    # Runtime watchdog for the perception stream; a message that stops
    # updating must stop motion just like a missing scan.
    'observation_timeout': (0.30, float),
}

ALL_SPEC_GROUPS = (
    COMMON_SPECS,
    PERCEPTION_SPECS,
    GOAL_SPECS,
    ODOM_SPECS,
    CONTROLLER_SPECS,
    PARAM_SPECS,
)


def declare_all(node):
    return declare_parameters(node, *ALL_SPEC_GROUPS)
