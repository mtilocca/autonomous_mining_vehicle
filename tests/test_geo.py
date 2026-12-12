import pytest

from mine_sim.geo import geodetic_to_local, local_to_geodetic


@pytest.mark.parametrize("xy", [(0, 0), (100, 250), (-3000, 4000)])
def test_roundtrip(xy):
    lat, lon = local_to_geodetic(*xy, lat0=-23.5, lon0=119.7)
    assert geodetic_to_local(lat, lon, -23.5, 119.7) == pytest.approx(xy, abs=1e-6)


def test_one_degree_latitude_is_about_111km():
    _, y = geodetic_to_local(1.0, 0.0, 0.0, 0.0)
    assert y == pytest.approx(111_319, rel=1e-3)
