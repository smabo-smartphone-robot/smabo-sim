"""smabo_sim/odom.py is smabo-mcu's odom.py: the same /odom from the same wheels."""

from pathlib import Path

MCU = Path(__file__).resolve().parents[2] / "smabo-mcu" / "odom.py"


def _code(path):
    """The file without its docstring (the copy says where it comes from)."""
    text = Path(path).read_text()
    return text.split('"""', 2)[2]


def test_the_copy_is_smabo_mcus():
    if not MCU.exists():
        import pytest
        pytest.skip("smabo-mcu is not next to smabo-sim")
    assert _code(Path(__file__).resolve().parents[1] / "smabo_sim" / "odom.py") == _code(MCU)
