import math
from pathlib import Path

import pytest
import yaml

CONFIG_DIR = Path(__file__).resolve().parents[1] / 'config'

LOOP_RATES = {
    'localization.yaml': ('blueberry_localization', 'control_rate'),
    'motion_arbiter.yaml': ('motion_arbiter', 'publish_rate'),
    'aisle_controller.yaml': ('aisle_controller', 'control_rate'),
    'row_nav_adapter.yaml': ('row_nav_adapter', 'control_rate'),
    'localization.yaml#rtk': ('rtk_adapter', 'publish_rate'),
}


@pytest.mark.parametrize('key,node,parameter', [
    (key, *value) for key, value in LOOP_RATES.items()
])
def test_loop_rates_are_configurable(key, node, parameter):
    filename = key.split('#', 1)[0]
    data = yaml.safe_load((CONFIG_DIR / filename).read_text()) or {}
    params = data[node]['ros__parameters']
    rate = float(params[parameter])
    assert math.isfinite(rate)
    assert rate > 0.0
