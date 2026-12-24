#!/usr/bin/env python3
"""Closed rectangular vessel: structured hexahedral mesh in ANSYS Fluent ASCII format (.msh).

Fluid volume = inner cavity of a closed box, L along x (sideways on the rover),
W along y (direction of travel), H along z (vessel axis).
Origin: centre of the inner bottom (x, y in [-L/2, L/2] x [-W/2, W/2], z in [z0, z0 + H]).
A grid plane lies exactly at the fill height, so patching the liquid below it gives a sharp interface.

Zones: cell zone `fluid`, face zones `interior-fluid`, `wall_bottom`, `wall_lid`,
`wall_xneg`, `wall_xpos`, `wall_yneg`, `wall_ypos` (all walls). Units: metres.

Examples
  python3 vessel_box_mesh.py --preset medium --out vessel_box_medium.msh
  python3 vessel_box_mesh.py --L 0.11 --W 0.065 --fill 0.0665 --preset coarse --out box_110x65.msh.gz
Fluent: File > Read > Mesh (reads .msh and .msh.gz).

Mesh file conventions (Fluent User's Guide, case/mesh file format): integers in hexadecimal;
each face lists its nodes, then the right cell cr and the left cell cl; curling the right hand along
the node order, the thumb points to cr. Boundary faces: cr = adjacent cell, cl = 0 (normal points
into the domain). The script checks this for every face before writing.
"""
import argparse
import gzip
import sys

import numpy as np

PRESETS = {  # sizes in metres: core, band (near the fill level), wall (first cell), band half-width, growth
    "coarse": dict(core=2.5e-3, band=1.25e-3, wall=2.5e-3, band_half=15e-3, growth=0.15),
    "medium": dict(core=2.0e-3, band=1.0e-3, wall=1.0e-3, band_half=15e-3, growth=0.15),
    "fine":   dict(core=1.5e-3, band=0.75e-3, wall=0.5e-3, band_half=15e-3, growth=0.15),
}


def distribute(a, b, size_fn, nsamp=20001):
    """Nodes on [a, b] equidistributing the size function (cells ~ size_fn)."""
    z = np.linspace(a, b, nsamp)
    inv = 1.0 / size_fn(z)
    F = np.concatenate([[0.0], np.cumsum(0.5 * (inv[1:] + inv[:-1]) * np.diff(z))])
    n = max(1, int(round(F[-1])))
    nodes = np.interp(np.linspace(0.0, F[-1], n + 1), F, z)
    nodes[0], nodes[-1] = a, b
    return nodes


def symmetric_nodes(half, p):
    s = lambda x: np.minimum(p["core"], p["wall"] + p["growth"] * (half - np.abs(x)))
    right = distribute(0.0, half, s)          # from the centre to the wall
    return np.concatenate([-right[::-1], right[1:]])


def vertical_nodes(H, fill, p):
    def s(z):
        d_bot, d_lid = z, H - z
        band = p["band"] + p["growth"] * np.maximum(0.0, np.abs(z - fill) - p["band_half"])
        wall = p["wall"] + p["growth"] * np.minimum(d_bot, d_lid)
        return np.minimum.reduce([np.full_like(z, p["core"]), band, wall])
    lower = distribute(0.0, fill, s)
    upper = distribute(fill, H, s)
    return np.concatenate([lower, upper[1:]])


def build(X, Y, Z):
    nx, ny, nz = len(X) - 1, len(Y) - 1, len(Z) - 1
    nid = lambda i, j, k: 1 + i + (nx + 1) * (j + (ny + 1) * k)
    cid = lambda i, j, k: 1 + i + nx * (j + ny * k)

    def faces_x(i):
        j, k = np.meshgrid(np.arange(ny), np.arange(nz), indexing="ij")
        j, k = j.ravel(), k.ravel()
        q = np.stack([nid(i, j, k), nid(i, j + 1, k), nid(i, j + 1, k + 1), nid(i, j, k + 1)], 1)  # normal +x
        return q, j, k

    def faces_y(j):
        i, k = np.meshgrid(np.arange(nx), np.arange(nz), indexing="ij")
        i, k = i.ravel(), k.ravel()
        q = np.stack([nid(i, j, k), nid(i, j, k + 1), nid(i + 1, j, k + 1), nid(i + 1, j, k)], 1)  # normal +y
        return q, i, k

    def faces_z(k):
        i, j = np.meshgrid(np.arange(nx), np.arange(ny), indexing="ij")
        i, j = i.ravel(), j.ravel()
        q = np.stack([nid(i, j, k), nid(i + 1, j, k), nid(i + 1, j + 1, k), nid(i, j + 1, k)], 1)  # normal +z
        return q, i, j

    interior = []
    for i in range(1, nx):
        q, j, k = faces_x(i)
        interior.append(np.column_stack([q, cid(i, j, k), cid(i - 1, j, k)]))
    for j in range(1, ny):
        q, i, k = faces_y(j)
        interior.append(np.column_stack([q, cid(i, j, k), cid(i, j - 1, k)]))
    for k in range(1, nz):
        q, i, j = faces_z(k)
        interior.append(np.column_stack([q, cid(i, j, k), cid(i, j, k - 1)]))
    interior = np.vstack(interior)

    zero = lambda n: np.zeros(n, dtype=np.int64)
    rev = lambda q: q[:, [0, 3, 2, 1]]        # flip the normal
    q, i, j = faces_z(0);  bottom = np.column_stack([q, cid(i, j, 0), zero(len(i))])
    q, i, j = faces_z(nz); lid = np.column_stack([rev(q), cid(i, j, nz - 1), zero(len(i))])
    q, j, k = faces_x(0);  xneg = np.column_stack([q, cid(0, j, k), zero(len(j))])
    q, j, k = faces_x(nx); xpos = np.column_stack([rev(q), cid(nx - 1, j, k), zero(len(j))])
    q, i, k = faces_y(0);  yneg = np.column_stack([q, cid(i, 0, k), zero(len(i))])
    q, i, k = faces_y(ny); ypos = np.column_stack([rev(q), cid(i, ny - 1, k), zero(len(i))])

    zx, zy, zz = np.meshgrid(X, Y, Z, indexing="ij")
    nodes = np.column_stack([zx.ravel(order="F"), zy.ravel(order="F"), zz.ravel(order="F")])
    walls = [("wall_bottom", bottom), ("wall_lid", lid), ("wall_xneg", xneg),
             ("wall_xpos", xpos), ("wall_yneg", yneg), ("wall_ypos", ypos)]
    return nodes, interior, walls, (nx, ny, nz)


def check(nodes, interior, walls, dims, X, Y, Z):
    nx, ny, nz = dims
    nc = nx * ny * nz
    cx, cy, cz = 0.5 * (X[1:] + X[:-1]), 0.5 * (Y[1:] + Y[:-1]), 0.5 * (Z[1:] + Z[:-1])
    gx, gy, gz = np.meshgrid(cx, cy, cz, indexing="ij")
    cc = np.column_stack([gx.ravel(order="F"), gy.ravel(order="F"), gz.ravel(order="F")])
    allf = np.vstack([interior] + [w for _, w in walls])
    p = nodes[allf[:, :4] - 1]
    fc = p.mean(axis=1)
    A = 0.5 * np.cross(p[:, 2] - p[:, 0], p[:, 3] - p[:, 1])      # area vector, right-hand rule
    cr, cl = allf[:, 4], allf[:, 5]
    ok_r = np.einsum("ij,ij->i", A, cc[cr - 1] - fc) > 0
    has_l = cl > 0
    ok_l = np.einsum("ij,ij->i", A[has_l], cc[cl[has_l] - 1] - fc[has_l]) < 0
    assert ok_r.all() and ok_l.all(), "face orientation"
    assert (cr > 0).all(), "boundary faces must have cr = adjacent cell"
    count = np.bincount(cr, minlength=nc + 1)[1:] + np.bincount(cl[has_l], minlength=nc + 1)[1:]
    assert (count == 6).all(), "every hex must have 6 faces"
    flux = np.einsum("ij,ij->i", fc, A) / 3.0                   # A points into cr, out of cl
    vol = -np.bincount(cr, weights=flux, minlength=nc + 1)[1:] + np.bincount(cl[has_l], weights=flux[has_l], minlength=nc + 1)[1:]
    dv = np.multiply.outer(np.multiply.outer(np.diff(X), np.diff(Y)), np.diff(Z)).ravel(order="F")
    assert np.allclose(vol, dv, rtol=1e-9, atol=1e-18) and (vol > 0).all(), "cell volumes"
    return vol.sum()


def stats(name, v):
    d = np.diff(v)
    r = np.maximum(d[1:] / d[:-1], d[:-1] / d[1:]) if len(d) > 1 else np.array([1.0])
    return f"{name}: {len(d):3d} cells, {d.min()*1e3:.2f}–{d.max()*1e3:.2f} mm, max neighbour ratio {r.max():.2f}"


def write_msh(path, nodes, interior, walls, dims, header):
    nn, nc = len(nodes), int(np.prod(dims))
    nf = len(interior) + sum(len(w) for _, w in walls)
    op = gzip.open if path.endswith(".gz") else open
    with op(path, "wt") as f:
        for line in header:
            f.write(f'(0 "{line}")\n')
        f.write("(2 3)\n")
        f.write(f"(10 (0 1 {nn:x} 0 3))\n(12 (0 1 {nc:x} 0))\n(13 (0 1 {nf:x} 0))\n")
        f.write(f"(10 (1 1 {nn:x} 1 3)(\n")
        np.savetxt(f, nodes, fmt="%.12e")
        f.write("))\n")
        f.write(f"(12 (2 1 {nc:x} 1 4))\n")                      # cell zone 2, active, all hexahedra
        first = 1
        zones = [(3, 2, "interior", "interior-fluid", interior)] + \
                [(4 + n, 3, "wall", name, w) for n, (name, w) in enumerate(walls)]
        for zid, bc, _, _, faces in zones:                       # bc 2 = interior, 3 = wall; face type 4 = quad
            last = first + len(faces) - 1
            f.write(f"(13 ({zid:x} {first:x} {last:x} {bc:x} 4)(\n")
            np.savetxt(f, faces, fmt="%x")
            f.write("))\n")
            first = last + 1
        f.write("(45 (2 fluid fluid)())\n")
        for zid, _, ztype, name, _ in zones:
            f.write(f"(45 ({zid} {ztype} {name})())\n")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--L", type=float, default=0.100, help="inner length along x, m (sideways on the rover)")
    ap.add_argument("--W", type=float, default=0.070, help="inner width along y, m (direction of travel)")
    ap.add_argument("--H", type=float, default=0.100, help="inner height along z, m")
    ap.add_argument("--fill", type=float, default=0.068, help="fill height, m (a grid plane is placed here)")
    ap.add_argument("--z0", type=float, default=0.0, help="z of the inner bottom, m")
    ap.add_argument("--preset", choices=PRESETS, default="medium")
    ap.add_argument("--core", type=float, help="override core cell size, m")
    ap.add_argument("--band", type=float, help="override cell size near the fill level, m")
    ap.add_argument("--wall", type=float, help="override first cell at walls, m")
    ap.add_argument("--band-half", type=float, help="override half-width of the fine band, m")
    ap.add_argument("--out", default="vessel_box.msh", help=".msh or .msh.gz")
    a = ap.parse_args(argv)
    p = dict(PRESETS[a.preset])
    for key in ("core", "band", "wall", "band_half"):
        if getattr(a, key) is not None:
            p[key] = getattr(a, key)
    assert 0 < a.fill < a.H

    X = symmetric_nodes(a.L / 2, p)
    Y = symmetric_nodes(a.W / 2, p)
    Z = vertical_nodes(a.H, a.fill, p) + a.z0
    nodes, interior, walls, dims = build(X, Y, Z)
    V = check(nodes, interior, walls, dims, X, Y, Z)
    assert np.isclose(V, a.L * a.W * a.H, rtol=1e-12)
    k_fill = int(np.argmin(np.abs(Z - (a.z0 + a.fill))))
    assert abs(Z[k_fill] - (a.z0 + a.fill)) < 1e-12
    dx, dy, dz = np.diff(X), np.diff(Y), np.diff(Z)
    ar = max(dx.max(), dy.max(), dz.max()) / min(dx.min(), dy.min(), dz.min())
    cells = np.multiply.outer(np.multiply.outer(dx, dy), dz)
    AR = np.maximum(np.maximum.outer(np.maximum.outer(dx, dy), dz) /
                    np.minimum.outer(np.minimum.outer(dx, dy), dz), 1.0)
    header = [f"closed box L={a.L:g} W={a.W:g} H={a.H:g} m, fill {a.fill:g} m, z0 {a.z0:g} m, preset {a.preset} {p}",
              "zones: fluid, interior-fluid, wall_bottom, wall_lid, wall_xneg, wall_xpos, wall_yneg, wall_ypos",
              "generated by vessel_box_mesh.py"]
    write_msh(a.out, nodes, interior, walls, dims, header)
    nx, ny, nz = dims
    print(f"{a.out}: {nx}x{ny}x{nz} = {cells.size} hex cells, {len(nodes)} nodes, "
          f"{len(interior) + sum(len(w) for _, w in walls)} faces")
    print(stats("x", X)); print(stats("y", Y)); print(stats("z", Z))
    print(f"grid plane at fill height: z = {Z[k_fill]:.6f} m (node layer {k_fill}); "
          f"liquid {np.sum(cells[:, :, :k_fill]):.6e} m3; max cell aspect ratio {AR.max():.2f}")
    print("checks passed: face orientation (right-hand rule -> cr), 6 faces per cell, volumes = dx*dy*dz, total = L*W*H")


if __name__ == "__main__":
    sys.exit(main())
