from ament_pep257.main import main
import pytest


@pytest.mark.linter
def test_pep257():
    assert main(argv=['wonder_dash_driver']) == 0
