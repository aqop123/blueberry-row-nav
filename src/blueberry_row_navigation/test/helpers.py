"""Shared test helpers for the orchestration package."""

from blueberry_row_navigation.params import ALL_SPEC_GROUPS
from blueberry_row_navigation.common.params import values_from_specs
from blueberry_row_navigation.common.testing import make_scan

__all__ = ['make_params', 'make_scan']


def make_params(**overrides):
    return values_from_specs(*ALL_SPEC_GROUPS, **overrides)
