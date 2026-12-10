"""Tests for the fusion diagnostics statistics helper."""

from blueberry_sim_bringup.fusion_diagnostics import summarise


def test_summarise_ignores_non_numeric_values():
    records = [
        {'d_C': 0.1, 'heading_error': None,
         'corridor_width': 1.7, 'confidence': 0.9},
        {'d_C': 0.3, 'heading_error': None,
         'corridor_width': 1.8, 'confidence': 0.8},
    ]
    result = summarise(records)
    assert abs(result['d_C']['mean'] - 0.2) < 1e-12
    assert abs(result['d_C']['std'] - 0.1) < 1e-12
    assert result['d_C']['min'] == 0.1
    assert result['d_C']['max'] == 0.3
    assert 'heading_error' not in result
