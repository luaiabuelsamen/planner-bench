import numpy as np

from planner_bench.scene import Box, Cylinder, Scene, Sphere, matrix_to_euler_xyz, quat_to_matrix


def test_box_distance_axis_aligned_and_rotated():
    b = Box(np.zeros(3), np.array([1.0, 0.5, 0.25]))
    np.testing.assert_allclose(b.distance(np.array([[2.0, 0, 0], [0, 0, 0], [2.0, 1.5, 0]])), [1.0, -0.25, np.sqrt(2)])
    s = np.sin(np.pi / 4)
    r = Box(np.zeros(3), np.array([1.0, 0.5, 0.25]), np.array([0, 0, s, s]))  # 90 deg about z: long side along y
    np.testing.assert_allclose(r.distance(np.array([[0, 2.0, 0], [2.0, 0, 0]])), [1.0, 1.5], atol=1e-12)


def test_sphere_and_cylinder():
    np.testing.assert_allclose(Sphere(np.zeros(3), 0.5).distance(np.array([[1.0, 0, 0]])), [0.5])
    c = Cylinder(np.zeros(3), 0.5, 2.0)
    np.testing.assert_allclose(c.distance(np.array([[1.0, 0, 0], [0, 0, 2.0], [0, 0, 0], [1.0, 0, 2.0]])),
                               [0.5, 1.0, -0.5, np.hypot(0.5, 1.0)])


def test_scene_roundtrip_and_empty():
    d = {"box": [{"name": "b", "position": [1, 2, 3], "half_extents": [0.1, 0.2, 0.3], "orientation_quat_xyzw": [0, 0, 0, 1]}],
         "sphere": [{"name": "s", "position": [0, 0, 1], "radius": 0.2}], "cylinder": []}
    s = Scene.from_dict(d)
    assert Scene.from_dict(s.to_dict()).to_dict() == s.to_dict()
    assert np.isinf(Scene().distance(np.zeros((4, 3)))).all()


def test_euler_roundtrip():
    rng = np.random.default_rng(0)
    for _ in range(50):
        q = rng.normal(size=4); R = quat_to_matrix(q)
        r, p, y = matrix_to_euler_xyz(R)
        Rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
        Ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
        Rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
        np.testing.assert_allclose(Rz @ Ry @ Rx, R, atol=1e-9)
