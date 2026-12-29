from fan_bracket_cad import strength


def test_strength_checks_pass():
    assert strength.main() == 0
