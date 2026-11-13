"""Orientation must survive BFC directives, caching and nested reflections."""

import numpy as np
import pytest

from lego_technic_sim.ldraw.model import Triangle
from lego_technic_sim.ldraw.parser import LDrawParser
from lego_technic_sim.physics.mesh_properties import mesh_volume_and_com
from tests.test_mesh_properties import make_cube_triangles


def signed_volume(triangles):
    return sum(np.dot(t.v0, np.cross(t.v1, t.v2))/6 for t in triangles)


def write_cube(path, *, clockwise=False):
    triangles = make_cube_triangles()
    path.write_text("0 BFC CERTIFY "+("CW\n" if clockwise else "CCW\n")
                    +"".join("3 16 "+" ".join(str(x) for v in
                              ((t.v0, t.v2, t.v1) if clockwise else (t.v0, t.v1, t.v2))
                              for x in v)+"\n" for t in triangles))


@pytest.mark.parametrize("mirror", [False, True])
def test_transformed_closed_mesh_preserves_orientation_volume_and_center(mirror):
    matrix = np.eye(4)
    matrix[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
    if mirror:
        matrix[:3, 0] *= -1
    matrix[:3, 3] = [130, -40, 70]
    original = make_cube_triangles(cx=4, cy=7, cz=-2)
    result = [t.transformed(matrix) for t in original]
    assert signed_volume(result) == pytest.approx(signed_volume(original))
    volume, center = mesh_volume_and_com(result)
    assert volume == pytest.approx(8000*.0004**3)
    assert center == pytest.approx((matrix @ [4, 7, -2, 1])[:3]*.0004)


@pytest.mark.parametrize("clockwise", [False, True])
def test_mixed_mirrored_subparts_do_not_cancel_and_cached_faces_are_unchanged(tmp_path, clockwise):
    write_cube(tmp_path/"cube.dat", clockwise=clockwise)
    (tmp_path/"pair.dat").write_text(
        "1 16 -30 0 0 1 0 0 0 1 0 0 0 1 cube.dat\n"
        "1 16 30 0 0 -1 0 0 0 1 0 0 0 1 cube.dat\n")
    parser = LDrawParser(parts_dir=tmp_path)
    cached = parser.parse_part(tmp_path/"cube.dat")
    before = signed_volume(cached)
    triangles = parser.parse_part(tmp_path/"pair.dat")
    assert signed_volume(triangles) == pytest.approx(16000)
    volume, center = mesh_volume_and_com(triangles)
    assert volume == pytest.approx(16000*.0004**3)
    assert center == pytest.approx([0, 0, 0], abs=1e-14)
    assert signed_volume(cached) == before


def test_invertnext_applies_only_to_next_reference_and_does_not_mutate_cache(tmp_path):
    write_cube(tmp_path/"cube.dat")
    (tmp_path/"shell.dat").write_text(
        "1 16 0 0 0 2 0 0 0 2 0 0 0 2 cube.dat\n"
        "0 BFC INVERTNEXT\n"
        "1 16 0 0 0 -1 0 0 0 1 0 0 0 1 cube.dat\n"
        "1 16 50 0 0 1 0 0 0 1 0 0 0 1 cube.dat\n")
    parser = LDrawParser(parts_dir=tmp_path)
    triangles = parser.parse_part(tmp_path/"shell.dat")
    assert signed_volume(triangles) == pytest.approx(64000)
    assert signed_volume(parser.parse_part(tmp_path/"cube.dat")) == pytest.approx(8000)


def test_nested_reflected_mpd_matches_referenced_part_geometry(tmp_path):
    write_cube(tmp_path/"cube.dat")
    model = tmp_path/"nested.mpd"
    model.write_text(
        "0 FILE root.ldr\n"
        "1 16 0 0 0 -1 0 0 0 1 0 0 0 1 child.ldr\n"
        "0 FILE child.ldr\n"
        "1 16 20 0 0 -1 0 0 0 1 0 0 0 1 cube.dat\n")
    parser = LDrawParser(parts_dir=tmp_path)
    build = parser.parse_build(model)
    assert signed_volume(build.parts[0].triangles) == pytest.approx(8000)
    assert mesh_volume_and_com(build.parts[0].triangles)[1] == pytest.approx([-.008, 0, 0])
    wrapper = tmp_path/"wrapper.dat"
    wrapper.write_text("1 16 0 0 0 -1 0 0 0 1 0 0 0 1 child.ldr\n")
    assert signed_volume(parser.parse_part(wrapper)) == pytest.approx(8000)


def test_cw_and_ccw_switches_apply_to_triangles_and_quads(tmp_path):
    path = tmp_path/"faces.dat"
    path.write_text(
        "0 BFC CW\n3 16 0 0 0 0 1 0 1 0 0\n"
        "0 BFC CCW\n3 16 0 0 0 1 0 0 0 1 0\n"
        "0 BFC CLIP CW\n4 16 0 0 0 0 1 0 1 1 0 1 0 0\n")
    triangles = LDrawParser().parse_part(path)
    for tri in triangles:
        assert np.cross(tri.v1-tri.v0, tri.v2-tri.v0)[2] > 0


def test_build_invertnext_propagates_through_inline_submodel(tmp_path):
    write_cube(tmp_path/"cube.dat")
    path = tmp_path/"inverted.mpd"
    path.write_text(
        "0 FILE root.ldr\n0 BFC INVERTNEXT\n"
        "1 16 0 0 0 1 0 0 0 1 0 0 0 1 child.ldr\n"
        "1 16 30 0 0 1 0 0 0 1 0 0 0 1 cube.dat\n"
        "0 FILE child.ldr\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 cube.dat\n")
    parts = LDrawParser(parts_dir=tmp_path).parse_build(path).parts
    assert [signed_volume(p.triangles) for p in parts] == pytest.approx([-8000, 8000])
