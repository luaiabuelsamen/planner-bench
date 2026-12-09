"""scripts/sets/spherize_urdf.py: the spheres cover the mesh (skipped without trimesh)."""
import sys
from pathlib import Path

import numpy as np
import pytest

trimesh = pytest.importorskip("trimesh")
pytest.importorskip("rtree")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "sets"))
from spherize_urdf import fit  # noqa: E402


@pytest.mark.parametrize("flat", [False, True])
def test_spheres_cover_a_box(flat):
    m = trimesh.creation.box((0.3, 0.1, 0.1)); m.apply_translation((0, 0, 0.05))
    C, R, info = fit(m, 0.03, np.random.default_rng(0), flat_bottom=flat, n_fit=1500, n_check=8000)
    pts = trimesh.sample.sample_surface_even(m, 8000, seed=1)[0]
    if flat:
        pts = pts[pts[:, 2] >= 0.01]
        assert (C[:, 2] - R).min() >= -1e-9          # nothing below the bottom face
    gap = (np.linalg.norm(pts[:, None] - C[None], axis=-1) - R[None]).min(1)
    assert gap.max() <= 1e-3                         # every sample inside a sphere
    assert info["reach_past_mesh_max_m"] < 0.05
