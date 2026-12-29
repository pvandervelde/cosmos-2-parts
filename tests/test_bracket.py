import pytest

from fan_bracket_cad import bracket, strength


def test_strength_checks_pass():
    assert strength.main() == 0


def test_radiator_port_is_above_the_pump_outlet():
    assert bracket.port_height() == pytest.approx(95.0)


def test_frame_holes_are_shared_between_the_plates():
    assert len(bracket.upper_case_holes) == 4
    assert len(bracket.lower_case_holes) == 8
