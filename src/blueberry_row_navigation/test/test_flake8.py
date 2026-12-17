"""Flake8 style check for the package."""

from ament_flake8.main import main_with_errors
import pytest


@pytest.mark.flake8
@pytest.mark.linter
def test_flake8():
    rc, errors = main_with_errors(argv=[])
    assert rc == 0, 'Found %d style errors:\n%s' % (
        len(errors), '\n'.join(errors))
