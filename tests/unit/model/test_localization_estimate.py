import pytest

from nuuops_sim.model import Detection, LocalizationEstimate, Pose

POSE = Pose(0, 0, 0)


@pytest.mark.parametrize("score", [-0.1, 1.1])
def test_score_outside_unit_range_is_rejected(score):
    with pytest.raises(ValueError, match="score"):
        LocalizationEstimate(POSE, score, 10.0, 1.0)


def test_negative_position_uncertainty_is_rejected():
    with pytest.raises(ValueError, match="position_uncertainty_mm"):
        LocalizationEstimate(POSE, 0.5, -1.0, 1.0)


def test_negative_heading_uncertainty_is_rejected():
    with pytest.raises(ValueError, match="heading_uncertainty_deg"):
        LocalizationEstimate(POSE, 0.5, 1.0, -1.0)


def test_detection_confidence_outside_unit_range_is_rejected():
    with pytest.raises(ValueError, match="confidence"):
        Detection("p1", 0, 0, 1.5)
