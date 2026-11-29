"""Times Manifold on the `icosphere_pair` scenario of `exedra_boolean_bench`.

Builds the same operands as the Rust benchmark (a unit icosphere, and a copy
rotated by XYZ Euler angles 0.3, 0.7, 0.11 then offset by 0.53, 0.31, 0.17,
both stored as f32) and prints one line per level and operation in the same
`key=value` form, so the two outputs line up. Timing covers the Boolean and
the evaluation of its result, from operands already built as `Manifold`s.

Usage: python manifold_compare.py [LEVEL ...] [--reps N]

Needs `numpy` and `manifold3d`. The PyPI wheel is multithreaded (TBB); a
source build without TBB is single-threaded:

    pip install --no-binary manifold3d manifold3d==3.5.5
"""

import math
import sys
import time
from importlib.metadata import version

import manifold3d
import numpy as np


def icosphere(subdivisions):
    """Unit icosphere with the faces of `exedra_primitives`' icosphere.

    Vertices match it up to rounding: they are normalized in f64 here.
    """
    phi = (1.0 + math.sqrt(5.0)) * 0.5
    positions = [
        (-1, phi, 0), (1, phi, 0), (-1, -phi, 0), (1, -phi, 0),
        (0, -1, phi), (0, 1, phi), (0, -1, -phi), (0, 1, -phi),
        (phi, 0, -1), (phi, 0, 1), (-phi, 0, -1), (-phi, 0, 1),
    ]
    positions = [np.asarray(p, np.float64) / np.linalg.norm(p) for p in positions]
    faces = [
        (0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11),
        (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6), (7, 1, 8),
        (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9),
        (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1),
    ]
    for _ in range(subdivisions):
        cache = {}

        def midpoint(a, b):
            key = (min(a, b), max(a, b))
            if key not in cache:
                p = positions[a] + positions[b]
                positions.append(p / np.linalg.norm(p))
                cache[key] = len(positions) - 1
            return cache[key]

        next_faces = []
        for a, b, c in faces:
            ab, bc, ca = midpoint(a, b), midpoint(b, c), midpoint(c, a)
            next_faces += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        faces = next_faces
    return np.asarray(positions, np.float64), np.asarray(faces, np.uint32)


def rotation(x, y, z):
    """XYZ Euler rotation, applied x first, as in the Rust benchmark."""
    sx, cx = math.sin(x), math.cos(x)
    sy, cy = math.sin(y), math.cos(y)
    sz, cz = math.sin(z), math.cos(z)
    rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return rz @ ry @ rx


def main():
    levels, reps = [], 5
    args = iter(sys.argv[1:])
    for arg in args:
        if arg == "--reps":
            reps = int(next(args))
        else:
            levels.append(int(arg))
    levels = levels or [3, 4, 5, 6]

    print(f"manifold3d={version('manifold3d')} numpy={np.__version__}")
    for level in levels:
        positions, faces = icosphere(level)
        moved = positions @ rotation(0.3, 0.7, 0.11).T + np.array([0.53, 0.31, 0.17])
        a = manifold3d.Manifold(manifold3d.Mesh(positions.astype(np.float32), faces))
        b = manifold3d.Manifold(manifold3d.Mesh(moved.astype(np.float32), faces))
        operations = [
            ("Union", lambda: a + b),
            ("Intersection", lambda: a ^ b),
            ("Difference", lambda: a - b),
        ]
        for name, operation in operations:
            operation().num_tri()  # warm up
            times = []
            for _ in range(reps):
                start = time.perf_counter_ns()
                result = operation()
                out_triangles = result.num_tri()
                times.append(time.perf_counter_ns() - start)
            times.sort()
            median = times[len(times) // 2]
            print(
                f"scenario=icosphere_pair subdivisions={level} "
                f"operand_triangles={len(faces)} op={name} status={result.status().name} "
                f"out_triangles={out_triangles} reps={reps} best_ns={times[0]} "
                f"median_ns={median} median_ns_per_operand_triangle={median // len(faces)}"
            )


if __name__ == "__main__":
    main()
