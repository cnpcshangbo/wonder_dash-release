from ament_flake8.main import main_with_errors
import pytest


@pytest.mark.linter
def test_flake8():
    code, errors = main_with_errors(argv=[])
    assert code == 0, '\n'.join(errors)
