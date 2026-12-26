import itertools

import numpy as np
import pytest

from isaac_utils.utils.texture_coordinates import in_meters

_CORNERS = np.array(list(itertools.product((-0.5, 0.5), repeat=3)))
_FACES = [[i for i in range(8) if _CORNERS[i][axis] == side] for axis in range(3) for side in (-0.5, 0.5)]
_QUADS = np.array([[a, b, d, c] for a, b, c, d in _FACES])


@pytest.mark.parametrize("size", [(12.0, 0.1, 2.5), (3.0, 4.5, 0.01)])
def test_a_box_of_any_size_measures_its_texture_in_meters(size: tuple[float, float, float]) -> None:
    coordinates = in_meters(_CORNERS, _QUADS.ravel(), np.full(6, 4), size).reshape(6, 4, 2)
    placed = _CORNERS[_QUADS] * np.array(size)
    for corner in range(4):
        along_box = np.linalg.norm(placed[:, corner] - placed[:, corner - 1], axis=1)
        along_picture = np.linalg.norm(coordinates[:, corner] - coordinates[:, corner - 1], axis=1)
        assert along_picture == pytest.approx(along_box)


def test_a_wall_starts_its_picture_in_the_upper_left_corner() -> None:
    coordinates = in_meters(_CORNERS, _QUADS.ravel(), np.full(6, 4), (4.0, 0.1, 2.5))
    front = dict(zip(map(tuple, _CORNERS[_QUADS[2]]), map(tuple, coordinates[8:12]), strict=True))
    assert front[(-0.5, -0.5, 0.5)] == pytest.approx((0.0, 0.0))
    assert front[(0.5, -0.5, -0.5)] == pytest.approx((4.0, -2.5))


def test_a_ceiling_is_laid_out_for_a_view_from_below() -> None:
    plane = np.array([[-0.5, -0.5, 0.0], [0.5, -0.5, 0.0], [0.5, 0.5, 0.0], [-0.5, 0.5, 0.0]])
    coordinates = in_meters(plane, np.arange(4), np.array([4]), (6.0, 3.0, 1.0), underside=True)
    assert coordinates == pytest.approx(np.array([[0.0, 0.0], [6.0, 0.0], [6.0, -3.0], [0.0, -3.0]]))
