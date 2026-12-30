# REV-21-1653 NEO 2.0 Brushless Motor as a library asset, Kraken-style like the other library motors: one lathe for the
# can, its back chamfer and the front chamfer; the mounting flange as its outline (holes filled, flats and the edge slot
# kept); the bearing boss with the bearing face; the output shaft as a hex prism; the sensor connector and the three
# phase-lead stubs as plain boxes. Screws, the spline, the back-face notches and the connector pins are left out.
#   bl.sh neo2_src.blend --python neo2_asset.py -- <staged.blend>
# Source: part_extract.py output (one fused mesh, mm in metres, 7 colours). The extract frame is tilted: the motor axis
# is the normal of the biggest flat-face cluster, the centre a circle fit of the shaft wall.
# Asset frame: Z up = the shaft direction, origin on the axis at the mounting face, +X toward the connector/leads.
# Collections as the electronics assets: HP (the CAD, excluded), LP (the pieces), Asset (the joined asset object).
import bpy, bmesh, sys, os, math, json
import numpy as np
from mathutils import Matrix, Vector
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import elec_asset_lib as E  # noqa: E402
import paths  # noqa: E402

OUT = sys.argv[sys.argv.index("--") + 1:][0]
NAME = "REV-21-1653 (NEO 2.0 Brushless Motor)"
NSEG = int(os.environ.get("NEO_NSEG", "16"))
TOL = float(os.environ.get("NEO_TOL", "0.4"))
src = next(o for o in bpy.data.objects if o.type == 'MESH')
V, T = E.tri_arrays_mm([src])
src.data.calc_loop_triangles()
MI = np.array([t.material_index for t in src.data.loop_triangles])
A, B, C = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
cr = np.cross(B - A, C - A); AR = 0.5 * np.linalg.norm(cr, axis=1); N = cr / np.maximum(2 * AR[:, None], 1e-12)
# ---------------------------------------------------------------- frame
cand = N[np.argsort(-AR)[:400]]
d = max(cand, key=lambda v: AR[np.abs(N @ v) > 0.999].sum())
fl = np.abs(N @ d) > 0.999
d = (N[fl] * np.sign(N[fl] @ d)[:, None] * AR[fl, None]).sum(0); d /= np.linalg.norm(d)
SHAFT_MAT = 0
if (V[T[MI == SHAFT_MAT]].reshape(-1, 3) @ d).mean() < (V @ d).mean():
    d = -d
e1 = np.cross(d, [0, 0, 1.0]); e1 /= np.linalg.norm(e1); e2 = np.cross(d, e1)
R0 = np.stack([e1, e2, d])            # rows: new x, y, z
rng = np.random.default_rng(0)
idx = rng.choice(len(T), 400000, p=AR / AR.sum()); u = rng.random(len(idx)); v = rng.random(len(idx)); f = u + v > 1
u[f] = 1 - u[f]; v[f] = 1 - v[f]
P = (A[idx] + (B[idx] - A[idx]) * u[:, None] + (C[idx] - A[idx]) * v[:, None]) @ R0.T
PN = N[idx] @ R0.T; PM = MI[idx]
side = np.abs(PN[:, 2]) < 0.05


def fit(Q):
    Am = np.c_[2 * Q, np.ones(len(Q))]; b = (Q ** 2).sum(1); s = np.linalg.lstsq(Am, b, rcond=None)[0]
    return s[:2], math.sqrt(s[2] + s[:2] @ s[:2])


sh = (PM == SHAFT_MAT) & side & (P[:, 2] > np.percentile(P[PM == SHAFT_MAT, 2], 60))
c_ax, r_shaft = fit(P[sh][:, :2])
# mounting face: biggest +z flat area between r 12 and 28
rad = np.linalg.norm(P[:, :2] - c_ax, axis=1)
mf = (PN[:, 2] > 0.999) & (rad > 12) & (rad < 28)
h_face = float(np.median(P[mf, 2]))
# connector direction: the coloured lead stubs (mats 3, 4, 5)
leads = np.isin(PM, (3, 4, 5))
g = (P[leads, :2] - c_ax).mean(0); ang = math.atan2(g[1], g[0])
Rz = np.array([[math.cos(-ang), -math.sin(-ang), 0], [math.sin(-ang), math.cos(-ang), 0], [0, 0, 1]])
M_fr = Rz @ R0                        # source (mm) -> asset axes; then subtract the origin
org = Rz @ np.array([c_ax[0], c_ax[1], h_face])
to_asset = lambda X: X @ M_fr.T - org
P = (P + 0) @ Rz.T - org; PN = PN @ Rz.T
VA = to_asset(V)
rad = np.linalg.norm(P[:, :2], axis=1); h = P[:, 2]; ang_s = np.degrees(np.arctan2(P[:, 1], P[:, 0]))
print(f"NEO axis {d.round(4)} shaft r {r_shaft:.2f} face h {h_face:.2f} -> z range {h.min():.2f}..{h.max():.2f}", flush=True)

# ---------------------------------------------------------------- measurements (asset frame, mm)
z_back, z_tip = float(h.min()), float(h.max())
# envelope radius per 0.25 mm: median of 12 sector maxima (connectors and flange flats ignored)
bins = np.arange(z_back, z_tip + 0.25, 0.25)
env = []
for z0 in bins:
    s = (h >= z0) & (h < z0 + 0.25)
    secs = [rad[s & (ang_s >= a0) & (ang_s < a0 + 30)].max(initial=0) for a0 in range(-180, 180, 30)]
    env.append(float(np.median(secs)))
env = np.array(env)
r_can = float(np.median(env[(bins > z_back + 6) & (bins < -15)]))
print("NEO can r", round(r_can, 2), flush=True)
for z0, r_ in zip(bins, env):
    if z0 < z_back + 5 or (-15 < z0 < 6):
        print(f"  env z {z0:6.2f} r {r_:5.2f}", flush=True)
# boss and bearing: top-face heights per radius for +z faces in front of the mounting face
for r0 in np.arange(0, 12, 0.5):
    s = (PN[:, 2] > 0.98) & (rad >= r0) & (rad < r0 + 0.5) & (h > -0.5) & (h < 8)
    if s.sum() > 5:
        hs = np.unique(np.round(h[s], 1)); mats = np.bincount(PM[s], minlength=7).tolist()
        print(f"  face r {r0:4.1f} z {hs[:6].tolist()} mats {mats}", flush=True)
# shaft
shz = h[(PM == SHAFT_MAT) & (rad < r_shaft + 0.8)]
print(f"NEO shaft r {r_shaft:.2f} z {shz.min():.2f}..{shz.max():.2f}", flush=True)
# connector pieces per colour (oriented boxes in the asset frame: x radial since +X points at the leads)
boxes = {}
for m in (3, 4, 5, 6):
    s = PM == m
    boxes[m] = (P[s].min(0), P[s].max(0))
    print(f"NEO mat {m} lo {P[s].min(0).round(2)} hi {P[s].max(0).round(2)}", flush=True)
s = (PM == 1) & (rad > 30.3) & (h < 0)
if s.any():
    print(f"NEO grey outside r 30.3 below the face: lo {P[s].min(0).round(2)} hi {P[s].max(0).round(2)} n {s.sum()}", flush=True)
for r0 in (20, 24, 26, 28, 29):
    s_ = (PN[:, 2] < -0.98) & (rad >= r0) & (rad < r0 + 2) & (h > -9) & (h < -0.3)
    if s_.sum():
        hh, cnt = np.unique(np.round(h[s_], 1), return_counts=True)
        print(f"  underside r {r0}-{r0+2}: " + ", ".join(f"{a}:{b}" for a, b in zip(hh, cnt) if b > 20), flush=True)
for zb in ((-8, -6), (-6, -4), (-4, -2), (-2, -0.2)):
    s_ = (PM == 1) & (h > zb[0]) & (h < zb[1])
    a_ = np.degrees(np.arctan2(P[s_, 1], P[s_, 0]))
    prof = [round(float(rad[s_][(a_ >= a0) & (a_ < a0 + 20)].max(initial=0)), 1) for a0 in range(-180, 180, 20)]
    print(f"  band {zb}: sector max r {prof}", flush=True)
json.dump({"axis": d.tolist(), "M_fr": M_fr.tolist(), "org": org.tolist(), "r_can": r_can, "z": [z_back, z_tip]},
          open(os.path.splitext(OUT)[0] + "_frame.json", "w"), indent=1)
if os.environ.get("NEO_PROBE"):
    print("NEO nan in P", int(np.isnan(P).sum()), flush=True)
    raise SystemExit(0)

# ---------------------------------------------------------------- build (mm, asset frame)
for c_ in ("HP", "LP", "Asset"):
    E.coll(c_)
HP, LP, ASSET = (bpy.data.collections[c_] for c_ in ("HP", "LP", "Asset"))
RM = os.path.join(os.path.dirname(paths.components()), "Materials", "RobotMaterials.blend")
MN = ["Plastic - Black", "Steel - Machined", "Plastic - White", "Plastic - Red"]
M = E.robot_materials(MN, RM, relative=True)
BLACK, STEEL, WHITE, RED = (M[n] for n in MN)


def revolve(name, prof, nseg, mats):
    """prof: [(r, z, material of the segment to the next point)], open polyline from the axis (or a ring) to the axis."""
    bm = bmesh.new(); rings = []
    for r_, z_, _ in prof:
        if r_ < 1e-6:
            rings.append([bm.verts.new((0, 0, z_))])
        else:
            rings.append([bm.verts.new((r_ * math.cos(2 * math.pi * k / nseg), r_ * math.sin(2 * math.pi * k / nseg), z_))
                          for k in range(nseg)])
    for i in range(len(prof) - 1):
        a_, b_ = rings[i], rings[i + 1]; mi = prof[i][2]
        for k in range(nseg):
            k2 = (k + 1) % nseg
            if len(a_) == 1 and len(b_) == 1:
                continue
            fv = (a_[0], b_[k2], b_[k]) if len(a_) == 1 else (a_[k], a_[k2], b_[0]) if len(b_) == 1 else (a_[k], a_[k2], b_[k2], b_[k])
            bm.faces.new(fv).material_index = mi
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-6)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name); bm.to_mesh(me); bm.free()
    for m_ in mats:
        me.materials.append(m_)
    ob_ = bpy.data.objects.new(name, me); LP.objects.link(ob_)
    return ob_


def oriented_prism(name, pts, nside, mat, collection):
    """Plain stub along the points' principal axis: n-gon prism of their mean radius about that axis."""
    c0 = pts.mean(0); w_, ev = np.linalg.eigh(np.cov((pts - c0).T)); ax = ev[:, -1]
    t = (pts - c0) @ ax; t0, t1 = np.percentile(t, 0.5), np.percentile(t, 99.5)
    rr = float(np.percentile(np.linalg.norm((pts - c0) - np.outer(t, ax), axis=1), 95))
    a1 = np.cross(ax, [0, 0, 1.0]); a1 = a1 / np.linalg.norm(a1) if np.linalg.norm(a1) > 1e-6 else np.array([1.0, 0, 0])
    a2 = np.cross(ax, a1)
    bm = bmesh.new()
    lo = [bm.verts.new(c0 + ax * t0 + rr * (a1 * math.cos(2 * math.pi * k / nside) + a2 * math.sin(2 * math.pi * k / nside))) for k in range(nside)]
    hi = [bm.verts.new(c0 + ax * t1 + rr * (a1 * math.cos(2 * math.pi * k / nside) + a2 * math.sin(2 * math.pi * k / nside))) for k in range(nside)]
    bm.faces.new(lo[::-1]); bm.faces.new(hi)
    for k in range(nside):
        bm.faces.new((lo[k], lo[(k + 1) % nside], hi[(k + 1) % nside], hi[k]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name); bm.to_mesh(me); bm.free(); me.materials.append(mat)
    ob_ = bpy.data.objects.new(name, me); collection.objects.link(ob_)
    return ob_, (c0, ax, t0, t1, rr)


def oriented_box(name, pts, mat, collection):
    """Box of the points, oriented by their principal directions in XY (Z kept)."""
    c0 = pts[:, :2].mean(0); w_, ev = np.linalg.eigh(np.cov((pts[:, :2] - c0).T)); vt = ev[:, ::-1].T  # rows: principal dirs
    q = (pts[:, :2] - c0) @ vt.T
    lo_, hi_ = np.percentile(q, 0.5, axis=0), np.percentile(q, 99.5, axis=0)
    z0, z1 = np.percentile(pts[:, 2], 0.5), np.percentile(pts[:, 2], 99.5)
    sq = np.array([[lo_[0], lo_[1]], [hi_[0], lo_[1]], [hi_[0], hi_[1]], [lo_[0], hi_[1]]]) @ vt + c0
    if E.area(sq) < 0:
        sq = sq[::-1]
    ob_ = E.prism(name, sq, z0, z1, collection=collection); E.set_materials(ob_, [mat])
    return ob_, (hi_ - lo_, z0, z1)


# body lathe: back face, back chamfer, can, front cone up to just under the flange flats
R_CAN = round(r_can, 2)
zc = lambda r_: -12.25 + (r_ - R_CAN) * (12.25 - 7.0) / (30.0 - R_CAN)   # front cone z at radius r
R_TOP = float(os.environ.get("NEO_R_TOP", "28.4"))
back_r = float(env[0])
z_bc = float(bins[np.argmax(env >= R_CAN - 0.02)])
body = revolve("neo2 body", [(0, z_back, 0), (back_r, z_back, 0), (R_CAN, z_bc, 0), (R_CAN, -12.25, 0), (R_TOP, zc(R_TOP), 0),
                             (0, zc(R_TOP), 0)], NSEG, [BLACK])
# flange: outline of the mounting plate between the front cone and the face (holes filled, flats and slot kept)
def polar_outline(sel, step_deg=0.5, tol=TOL):
    """Star-shaped outline: max radius of the selected samples per angle bin (flats, edge slots and notches kept;
    holes and pockets inside the outline ignored), Douglas-Peucker simplified."""
    a_ = np.degrees(np.arctan2(P[sel, 1], P[sel, 0])); r_ = rad[sel]
    nb = int(round(360 / step_deg)); k = ((a_ + 180) / step_deg).astype(int) % nb
    rm = np.full(nb, np.nan)
    for i in range(nb):
        s_ = r_[k == i]
        if len(s_):
            rm[i] = s_.max()
    ok = ~np.isnan(rm); ii = np.arange(nb)
    rm[~ok] = np.interp(ii[~ok], ii[ok], rm[ok], period=nb)
    th = np.radians(-180 + (ii + 0.5) * step_deg)
    L = np.stack([rm * np.cos(th), rm * np.sin(th)], 1)
    return E.dp(L, tol)


Z_PLATE = -3.0     # underside of the mounting plate (measured: -z faces at r 26..31)


def section_outline(zcut, mats=(1,), step_deg=0.5, tol=TOL):
    """Exact CAD section of the body colour at z = zcut (asset frame), segments sampled every 0.1 mm, outer polar
    envelope per angle bin, Douglas-Peucker."""
    sel = np.isin(MI, mats)
    Ta = T[sel]; Z = VA[:, 2]
    pts = []
    for tri in Ta:
        zz = Z[tri]
        if zz.min() > zcut or zz.max() < zcut:
            continue
        cut = []
        for i_, j_ in ((0, 1), (1, 2), (2, 0)):
            a_, b_ = VA[tri[i_]], VA[tri[j_]]
            if (a_[2] - zcut) * (b_[2] - zcut) < 0:
                t_ = (zcut - a_[2]) / (b_[2] - a_[2]); cut.append(a_[:2] + (b_[:2] - a_[:2]) * t_)
        if len(cut) == 2:
            n_ = max(2, int(np.linalg.norm(cut[1] - cut[0]) / 0.1) + 1)
            pts.append(cut[0] + np.outer(np.linspace(0, 1, n_), cut[1] - cut[0]))
    Q = np.vstack(pts)
    a_ = np.degrees(np.arctan2(Q[:, 1], Q[:, 0])); r_ = np.linalg.norm(Q, axis=1)
    nb = int(round(360 / step_deg)); k = ((a_ + 180) / step_deg).astype(int) % nb
    rm = np.full(nb, np.nan)
    order = np.argsort(r_)
    rm[k[order]] = r_[order]          # last write wins = largest radius per bin
    ok = ~np.isnan(rm); ii = np.arange(nb)
    rm[~ok] = np.interp(ii[~ok], ii[ok], rm[ok], period=nb)
    th = np.radians(-180 + (ii + 0.5) * step_deg)
    L = np.stack([rm * np.cos(th), rm * np.sin(th)], 1)
    L = E.dp(L, tol)
    return L if E.area(L) > 0 else L[::-1]


flanges = []
# one prism of the plate outline over the whole flange height (the recess under the plate around the leads filled)
TIERS = (("neo2 flange", -1.5, zc(R_TOP) - 0.05, 0.0),) if not os.environ.get("NEO_TWO_TIER") else     (("neo2 plate", -1.5, Z_PLATE, 0.0), ("neo2 flange", -5.0, zc(R_TOP) - 0.05, Z_PLATE + 0.05))
for nm, zcut, z0_, z1_ in TIERS:
    L_ = section_outline(zcut)
    o_ = E.prism(nm, L_, z0_, z1_, collection=LP); E.set_materials(o_, [BLACK]); flanges.append(o_)
    rr_ = np.linalg.norm(L_, axis=1)
    print(f"NEO {nm} outline {len(L_)} verts, area {abs(E.area(L_)):.0f} mm2, r {rr_.min():.2f}..{rr_.max():.2f}", flush=True)

# boss with the bearing face (steel disc; the shaft passes through it)
boss = revolve("neo2 boss", [(0, -0.2, 0), (9.5, -0.2, 0), (9.5, 3.5, 0), (8.0, 3.5, 0), (8.0, 2.55, 1), (0, 2.55, 1)], 12,
               [BLACK, STEEL])
# shaft: hex prism, corners at the spline's tip radius
r_tip = float(np.percentile(rad[(PM == SHAFT_MAT) & (h > 6)], 99.5))
shaft = E.prism("neo2 shaft", E.circle((0, 0), r_tip, 6, start=math.pi / 6), 2.0, z_tip, collection=LP)
E.set_materials(shaft, [STEEL])
# connector and leads as plain shapes
conn, cinfo = oriented_box("neo2 connector", P[PM == 6], WHITE, LP)
leads_ = []
# the three phase leads are parallel posts lying in the flange plane: one shared direction (their principal axes in XY,
# sign-aligned and averaged), round posts of the CAD's diameter (their Z extent), each spanning its own points
axes = []
for m_ in (3, 4, 5):
    q_ = P[PM == m_][:, :2]; w_, ev = np.linalg.eigh(np.cov((q_ - q_.mean(0)).T)); ax_ = ev[:, -1]
    axes.append(ax_ if ax_ @ np.array([1.0, 0.0]) > 0 else -ax_)
ax2 = np.mean(axes, 0); ax2 /= np.linalg.norm(ax2); ax3 = np.array([ax2[0], ax2[1], 0.0])
for m_, mat_ in ((3, BLACK), (4, RED), (5, WHITE)):
    q_ = P[PM == m_]
    zc_, r_l = (q_[:, 2].min() + q_[:, 2].max()) / 2, (q_[:, 2].max() - q_[:, 2].min()) / 2
    t_ = q_[:, :2] @ ax2; nrm2 = np.array([-ax2[1], ax2[0]]); sc_ = np.median(q_[:, :2] @ nrm2)
    t0_, t1_ = np.percentile(t_, 0.5), np.percentile(t_, 99.5)
    c0 = np.array([*(ax2 * t0_ + nrm2 * sc_), zc_])
    a1 = np.array([nrm2[0], nrm2[1], 0.0]); a2 = np.cross(ax3, a1)
    bm = bmesh.new()
    rg = [[bm.verts.new(c0 + ax3 * tt + r_l * (a1 * math.cos(2 * math.pi * k / 6) + a2 * math.sin(2 * math.pi * k / 6))) for k in range(6)]
          for tt in (0.0, t1_ - t0_)]
    bm.faces.new(rg[0][::-1]); bm.faces.new(rg[1])
    for k in range(6):
        bm.faces.new((rg[0][k], rg[0][(k + 1) % 6], rg[1][(k + 1) % 6], rg[1][k]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me_ = bpy.data.meshes.new(f"neo2 lead {m_}"); bm.to_mesh(me_); bm.free(); me_.materials.append(mat_)
    o_ = bpy.data.objects.new(me_.name, me_); LP.objects.link(o_); leads_.append(o_)
    print(f"NEO lead {m_}: axis {np.round(ax2, 3)} r {r_l:.2f} len {t1_ - t0_:.2f} z {zc_:.2f}", flush=True)
print(f"NEO connector box {np.round(cinfo[0], 2)} z {cinfo[1]:.2f}..{cinfo[2]:.2f}", flush=True)
parts = [body] + flanges + [boss, shaft, conn] + leads_
for p_ in parts:
    for f_ in p_.data.polygons:
        f_.use_smooth = True
    p_.data.set_sharp_from_angle(angle=math.radians(30))
asset = E.join(NAME, parts, ASSET)
asset.data.set_sharp_from_angle(angle=math.radians(30))
# metres
for o_ in [asset] + parts:
    o_.data.transform(Matrix.Scale(0.001, 4))
# HP: the CAD in the asset frame
if src.name not in HP.objects:
    HP.objects.link(src)
for c_ in list(src.users_collection):
    if c_ != HP:
        c_.objects.unlink(src)
M4 = Matrix(M_fr.tolist()).to_4x4(); M4.translation = Vector((-org / 1000).tolist())
src.data.transform(M4); src.matrix_world = Matrix.Identity(4)
bpy.context.view_layer.layer_collection.children["HP"].exclude = True
print(f"NEO asset tris {E.tris(asset)} open edges {E.open_edges(asset)} dims mm {[round(x * 1000, 2) for x in asset.dimensions]}",
      flush=True)
for p_ in parts:
    print(f"   {p_.name}: {E.tris(p_)} tris mats {[m.name for m in p_.data.materials]} normal-out {sum((pp.center - Vector(np.mean([v.co for v in p_.data.vertices], 0))).dot(pp.normal) > 0 for pp in p_.data.polygons)}/{len(p_.data.polygons)}", flush=True)
bpy.context.preferences.filepaths.save_version = 0
bpy.ops.wm.save_as_mainfile(filepath=OUT, compress=True, relative_remap=True)
print("NEO saved", OUT, flush=True)
