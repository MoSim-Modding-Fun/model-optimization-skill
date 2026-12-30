# WCP-1655 ThroughBore Powered by CANcoder (1/2in hex) as a library asset in the house electronics style (like
# tbe_asset.py: LP + Cutters -> one Asset object, RobotMaterials finishes linked relative, the CAD in an excluded HP).
# Workflow: part_extract.py (FRAME=normals; one fused mesh, 4 colours) -> wtbe_asset.py -> asset_prune.py <staged> 1000
#   "Asset" -> gapcheck.py -> asset_finalize.py.        bl.sh wtbe_src.blend --python wtbe_asset.py -- <staged.blend>
# Measured from the CAD in its own frame (z = bore axis, x toward the connector end; mm):
#   body = the rounded-end slab's outline (exact section, polar envelope) between its faces (z -7.8 / 8.0); bore r 10.3
#   with 1.1 mm counterbores r 12.6 on both faces; the light ring (r 9.0..10.2, faces 0.1 under the counterbore floors);
#   the rotor (hub r 7.75 nearly flush, flange r 9.25) with the 1/2in hex; the #10 mounting hole (r 2.45) with 3/8in
#   hex nut pockets from both faces; the Molex SL pocket in the connector end; the green LED light pipe (dot on the
#   -z face, window on the +y side). Pins, the split line, the rotor chamfers and small notches are left out.
# Asset frame: Z up = +z of the CAD, origin on the bore axis at the -z face, +X toward the connector end.
import bpy, bmesh, sys, os, math, json
import numpy as np
from mathutils import Matrix, Vector
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import elec_asset_lib as E  # noqa: E402
import paths  # noqa: E402

OUT = sys.argv[sys.argv.index("--") + 1:][0]
NAME = "WCP-1655 (ThroughBore Encoder)"
TOL = float(os.environ.get("ENC_TOL", "0.25"))
NS = int(os.environ.get("ENC_NSEG", "16"))
src = next(o for o in bpy.data.objects if o.type == 'MESH')
V, T = E.tri_arrays_mm([src])
src.data.calc_loop_triangles()
MI = np.array([t.material_index for t in src.data.loop_triangles])
Z_BOT, Z_TOP = -7.8, 8.0


def section_segments(axis, t, mats=None):
    """Exact section segments of the CAD (mm) at axis = t, as 2D points in the other two axes."""
    k = "xyz".index(axis); u_, v_ = [i for i in range(3) if i != k]
    sel = np.ones(len(T), bool) if mats is None else np.isin(MI, mats)
    segs = []
    for tri in T[sel]:
        c = V[tri, k]
        if c.min() > t or c.max() < t:
            continue
        cut = []
        for i_, j_ in ((0, 1), (1, 2), (2, 0)):
            a_, b_ = V[tri[i_]], V[tri[j_]]
            if (a_[k] - t) * (b_[k] - t) < 0:
                s_ = (t - a_[k]) / (b_[k] - a_[k]); p_ = a_ + (b_ - a_) * s_; cut.append(np.array([p_[u_], p_[v_]]))
        if len(cut) == 2:
            segs.append((cut[0], cut[1]))
    return segs


def polar_outline(segs, c, step_deg=0.5, tol=TOL):
    pts = np.vstack([a_ + np.outer(np.linspace(0, 1, max(2, int(np.linalg.norm(b_ - a_) / 0.1) + 1)), b_ - a_) for a_, b_ in segs])
    q = pts - c; a_ = np.degrees(np.arctan2(q[:, 1], q[:, 0])); r_ = np.linalg.norm(q, axis=1)
    nb = int(round(360 / step_deg)); k = ((a_ + 180) / step_deg).astype(int) % nb
    rm = np.full(nb, np.nan); o_ = np.argsort(r_); rm[k[o_]] = r_[o_]
    ok = ~np.isnan(rm); ii = np.arange(nb); rm[~ok] = np.interp(ii[~ok], ii[ok], rm[ok], period=nb)
    th = np.radians(-180 + (ii + 0.5) * step_deg)
    L = E.dp(c + np.stack([rm * np.cos(th), rm * np.sin(th)], 1), tol)
    return L if E.area(L) > 0 else L[::-1]


def loops_at(axis, t, mats=None):
    return [L for L in E.chain([(a_, b_) for a_, b_ in section_segments(axis, t, mats)], tol=1e-4)]


def hex_from_loops(loops, centre, area_lo, area_hi):
    """Hex (corner radius, corner angle) of the section loop around `centre` with an area in range."""
    best = None
    for L in loops:
        A_ = abs(E.area(L))
        if area_lo < A_ < area_hi and np.linalg.norm(L.mean(0) - centre) < 3.0:
            best = L if best is None or abs(A_ - (area_lo + area_hi) / 2) < abs(abs(E.area(best)) - (area_lo + area_hi) / 2) else best
    if best is None:
        return None
    x_, y_ = best[:, 0], best[:, 1]; x1, y1 = np.roll(x_, -1), np.roll(y_, -1); cr_ = x_ * y1 - x1 * y_
    c = np.array([((x_ + x1) * cr_).sum(), ((y_ + y1) * cr_).sum()]) / (3 * cr_.sum())   # polygon centroid
    r = np.linalg.norm(best - c, axis=1)
    af = math.sqrt(abs(E.area(best)) / (math.sqrt(3) / 2))
    # corner angle: the hex's 6-fold phase from the farthest points
    ph = np.angle(np.sum(np.exp(6j * np.arctan2(best[:, 1] - c[1], best[:, 0] - c[0])) * (r - r.mean())))
    return c, af, ph / 6


# ---------------------------------------------------------------- measurements
m2 = V[T[MI == 2].ravel()]
BC = (m2[:, :2].min(0) + m2[:, :2].max(0)) / 2                       # bore centre (light ring bbox)
body = polar_outline(section_segments("z", 3.0, mats=(0,)), np.array([0.0, 0.0]))
d_end = np.array([np.linalg.norm(np.cross(np.r_[b_ - a_, 0], np.r_[BC - a_, 0])[2:]) / max(np.linalg.norm(b_ - a_), 1e-9)
                  if (b_ - a_) @ (BC - a_) > 0 and (a_ - b_) @ (BC - b_) > 0 else min(np.linalg.norm(BC - a_), np.linalg.norm(BC - b_))
                  for a_, b_ in zip(body, np.roll(body, -1, 0))])
print(f"ENC body outline: closest edge to the bore axis {d_end.min():.2f} mm", flush=True)
lo_rot = hex_from_loops(loops_at("z", 0.0, mats=(0,)), BC, 110, 170)
lo_nut = hex_from_loops(loops_at("z", 5.0, mats=(0,)), np.array([8.7, -0.06]), 60, 100)
print(f"ENC bore centre {BC.round(3)}; body outline {len(body)} verts, x {body[:, 0].min():.2f}..{body[:, 0].max():.2f} "
      f"y {body[:, 1].min():.2f}..{body[:, 1].max():.2f}", flush=True)
print(f"ENC rotor hex {None if lo_rot is None else (lo_rot[0].round(2), round(lo_rot[1], 2), round(math.degrees(lo_rot[2]), 1))}", flush=True)
print(f"ENC nut hex {None if lo_nut is None else (lo_nut[0].round(2), round(lo_nut[1], 2), round(math.degrees(lo_nut[2]), 1))}", flush=True)
# connector opening: section just inside the end face (x = 28.8), loops other than the outer one
end_loops = sorted(loops_at("x", 28.8), key=lambda L: -abs(E.area(L)))
for L in end_loops[:6]:
    print(f"ENC end loop area {abs(E.area(L)):.1f} y {L[:, 0].min():.2f}..{L[:, 0].max():.2f} z {L[:, 1].min():.2f}..{L[:, 1].max():.2f}", flush=True)
# LED pieces
m1 = V[T[MI == 1].ravel()]
dot = m1[m1[:, 2] < Z_BOT + 0.05]; win = m1[m1[:, 1] > 12.3]
print(f"ENC LED dot x {dot[:, 0].min():.2f}..{dot[:, 0].max():.2f} y {dot[:, 1].min():.2f}..{dot[:, 1].max():.2f}; window "
      f"x {win[:, 0].min():.2f}..{win[:, 0].max():.2f} z {win[:, 2].min():.2f}..{win[:, 2].max():.2f} y max {win[:, 1].max():.2f}", flush=True)
if os.environ.get("ENC_PROBE"):
    raise SystemExit(0)

# ---------------------------------------------------------------- build (mm, CAD frame), then move to the asset frame
for c_ in ("HP", "LP", "Cutters", "Asset"):
    E.coll(c_)
HP, LP, CUT, ASSET = (bpy.data.collections[c_] for c_ in ("HP", "LP", "Cutters", "Asset"))
RM = os.path.join(os.path.dirname(paths.components()), "Materials", "RobotMaterials.blend")
MN = ["Plastic - Black", "Plastic - White", "LED - Green"]
M = E.robot_materials(MN, RM, relative=True)
BLACK, WHITE, GREEN = (M[n] for n in MN)
R_BORE, Z_CB_TOP, Z_CB_BOT = 10.3, 6.9, -6.7
R_CB = min(12.6, float(d_end.min()) - 0.35)   # the CAD's lip is ~0.2 mm: keep 0.35 mm of wall under the polygon outline          # bore, counterbore radius and floors
R_RING_IN, R_RING_OUT, Z_RING = 9.0, R_BORE + 0.15, (-6.6, 6.8)    # light ring, clipped 0.15 into the bore wall
R_HUB, Z_HUB, R_RFL, Z_RFL = 7.75, (-7.6, 7.8), 9.25, (-6.7, 6.9)  # rotor hub and flange
MH = np.array([8.72, -0.12]) if lo_nut is None else lo_nut[0]
R_MH, Z_NUT = 2.45, ((-9.0, -1.5), (3.3, 9.0))                     # #10 hole, nut pockets (from both faces)
X_CONN_FLOOR = 25.2


shell = E.prism("enc body", body, Z_BOT, Z_TOP, collection=LP); E.set_materials(shell, [BLACK])
shell = E.join("enc shell", [shell], ASSET)
cutters = []
c_ = E.prism("cut bore", E.circle(BC, R_BORE, NS), Z_BOT - 2, Z_TOP + 2, collection=CUT); cutters.append(c_)
c_ = E.prism("cut cb top", E.circle(BC, R_CB, NS), Z_CB_TOP, Z_TOP + 2, collection=CUT); cutters.append(c_)
c_ = E.prism("cut cb bot", E.circle(BC, R_CB, NS), Z_BOT - 2, Z_CB_BOT, collection=CUT); cutters.append(c_)
c_ = E.prism("cut mount hole", E.circle(MH, R_MH, 8), Z_BOT - 2, Z_TOP + 2, collection=CUT); cutters.append(c_)
if lo_nut is not None:
    for i_, (z0_, z1_) in enumerate(Z_NUT):
        c_ = E.prism(f"cut nut {i_}", E.circle(MH, lo_nut[1] / math.sqrt(3), 6, start=lo_nut[2]), z0_, z1_, collection=CUT)
        cutters.append(c_)
conn = E.dp(end_loops[1], 0.15)
conn = conn if E.area(conn) > 0 else conn[::-1]
c_ = E.prism("cut connector", conn, X_CONN_FLOOR, 40.0, collection=CUT, axis="x"); cutters.append(c_)
for c_ in cutters:
    E.set_materials(c_, [BLACK])
    E.boolean(shell, c_, 'DIFFERENCE')
print(f"ENC counterbore r {R_CB:.2f}; shell tris {E.tris(shell)} open {E.open_edges(shell)}", flush=True)
# light ring (tube) and rotor (hub + flange - hex)
ring = E.prism("enc ring", E.circle(BC, R_RING_OUT, NS), *Z_RING, collection=LP); E.set_materials(ring, [WHITE])
c_ = E.prism("cut ring bore", E.circle(BC, R_RING_IN, NS), Z_BOT - 2, Z_TOP + 2, collection=CUT); E.set_materials(c_, [WHITE])
ring_a = E.join("enc ring asset", [ring], ASSET); E.boolean(ring_a, c_, 'DIFFERENCE')
hub = E.prism("enc hub", E.circle(BC, R_HUB, NS), *Z_HUB, collection=LP); E.set_materials(hub, [BLACK])
rfl = E.prism("enc rotor flange", E.circle(BC, R_RFL, NS), *Z_RFL, collection=LP); E.set_materials(rfl, [BLACK])
rot_a = E.join("enc rotor asset", [hub], ASSET); E.boolean(rot_a, rfl, 'UNION')
hexc = BC if lo_rot is None else BC
c_ = E.prism("cut hex", E.circle(hexc, lo_rot[1] / math.sqrt(3), 6, start=lo_rot[2]), Z_BOT - 2, Z_TOP + 2, collection=CUT)
E.set_materials(c_, [BLACK]); E.boolean(rot_a, c_, 'DIFFERENCE')
# LED: dot on the -z face and the window on the +y side (proud by 0.02 mm of the CAD's own faces)
dc = np.array([(dot[:, 0].min() + dot[:, 0].max()) / 2, (dot[:, 1].min() + dot[:, 1].max()) / 2])
dr = max(dot[:, 0].max() - dot[:, 0].min(), dot[:, 1].max() - dot[:, 1].min()) / 2
led1 = E.prism("enc led dot", E.circle(dc, dr, 8), Z_BOT - 0.24, Z_BOT + 0.5, collection=LP); E.set_materials(led1, [GREEN])
y_side = float(win[:, 1].max())
led2 = E.box("enc led window", (win[:, 0].min(), y_side - 0.8, win[:, 2].min()), (win[:, 0].max(), y_side, win[:, 2].max()), collection=LP)
E.set_materials(led2, [GREEN])
asset = E.join(NAME, [shell, ring_a, rot_a, led1, led2], ASSET)
for o_ in (shell, ring_a, rot_a):
    bpy.data.objects.remove(o_)
E.tidy(asset, 1.0)
for p_ in asset.data.polygons:
    p_.use_smooth = True
asset.data.set_sharp_from_angle(angle=math.radians(30))
# asset frame: origin on the bore axis at the -z face, mm -> m
TR = Matrix.Translation((-BC[0], -BC[1], -Z_BOT))
for o_ in [asset] + list(LP.objects) + list(CUT.objects):
    o_.data.transform(TR); o_.data.transform(Matrix.Scale(0.001, 4))
if src.name not in HP.objects:
    HP.objects.link(src)
for c_ in list(src.users_collection):
    if c_ != HP:
        c_.objects.unlink(src)
src.data.transform(Matrix.Translation((-BC[0] / 1000, -BC[1] / 1000, -Z_BOT / 1000))); src.matrix_world = Matrix.Identity(4)
bpy.context.view_layer.layer_collection.children["HP"].exclude = True
for c_ in ("LP", "Cutters"):
    bpy.context.view_layer.layer_collection.children[c_].hide_viewport = True
print(f"ENC asset tris {E.tris(asset)} open edges {E.open_edges(asset)} dims mm {[round(x * 1000, 2) for x in asset.dimensions]}", flush=True)
import collections  # noqa: E402
cnt = collections.Counter()
for p_ in asset.data.polygons:
    cnt[asset.data.materials[p_.material_index].name] += len(p_.vertices) - 2
print("ENC tris by material", dict(cnt), flush=True)
json.dump({"tris": E.tris(asset), "bore_centre_cad": BC.tolist(), "rotor_hex_af": lo_rot[1], "nut_af": None if lo_nut is None else lo_nut[1],
           "frame": "origin on the bore axis at the -z face; z = CAD +z; x toward the connector end"},
          open(os.path.splitext(OUT)[0] + "_build.json", "w"), indent=1)
bpy.context.preferences.filepaths.save_version = 0
bpy.ops.wm.save_as_mainfile(filepath=OUT, compress=True, relative_remap=True)
print("ENC saved", OUT, flush=True)
