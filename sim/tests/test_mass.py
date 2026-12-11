from pathlib import Path

import numpy as np

from export_geom import load_geom
from geom_frames import load_pcb
from mass_props import assembled_meshes, combine, drone_mass_props, load_stl, mesh_props, point_props
from params import get

STL = Path(__file__).resolve().parents[2] / "3d" / "stl"


def cube_tris(a):
    """12 segitiga kubus 0..a (winding keluar)."""
    v = np.array([[x, y, z] for x in (0, a) for y in (0, a) for z in (0, a)], dtype=float)
    faces = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
             (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return np.array([[v[i], v[j], v[k]] for i, j, k in faces])


def test_assembled_stl_positions():
    m = assembled_meshes(load_geom())
    assert np.allclose([m["tray"][..., 2].min(), m["tray"][..., 2].max()], [-9.2, 0.0], atol=0.01)
    assert abs(m["cam_mount"][..., 2].min() - 3.8) < 0.01 and abs(m["frame"][..., 2].min()) < 0.01


def test_mesh_props_unit_cube():           # kubus 0..10 mm, 2 g
    com, I = mesh_props(cube_tris(10), 2.0)
    assert np.allclose(com, [5, 5, 5]) and np.allclose(I, np.eye(3) * 2 * 200 / 12)


def test_mesh_props_winding_independent():
    t = cube_tris(10)
    assert np.allclose(mesh_props(t[:, ::-1], 1.0)[1], mesh_props(t, 1.0)[1])


def test_combine_parallel_axis():
    m, com, I = combine([point_props([10, 0, 0], 1.0), point_props([-10, 0, 0], 1.0)])
    assert m == 2.0 and np.allclose(com, 0) and np.allclose(np.diag(I), [0, 200, 200])


def test_frame_stl_bbox():
    v = load_stl(STL / "frame.stl").reshape(-1, 3)
    assert np.allclose(v.min(0), [-41.08, -41.08, 0], atol=0.01) and np.allclose(v.max(0), [41.08, 41.08, 11.09], atol=0.01)


def test_drone_total_mass():
    names = ["m_frame", "m_tray", "m_fc", "m_battery", "m_wires", "m_screws"]
    expect = sum(get(n) for n in names) + 4 * (get("m_motor") + get("m_prop"))
    mp0 = drone_mass_props(load_geom(), load_pcb(), with_camera=False)
    mp1 = drone_mass_props(load_geom(), load_pcb(), with_camera=True)
    assert abs(mp0.mass_kg * 1000 - expect) < 1e-6
    assert abs(mp1.mass_kg * 1000 - expect - get("m_camera") - get("m_cam_mount")) < 1e-6


def test_camera_moves_com_forward_and_up():
    g, p = load_geom(), load_pcb()
    a, b = drone_mass_props(g, p, with_camera=False), drone_mass_props(g, p, with_camera=True)
    assert b.com_m[0] > a.com_m[0] and b.com_m[2] > a.com_m[2]


def test_inertia_physical():
    J = drone_mass_props(load_geom(), load_pcb()).inertia_kgm2
    assert np.allclose(J, J.T) and np.all(np.linalg.eigvalsh(J) > 0) and J[2, 2] > max(J[0, 0], J[1, 1])
