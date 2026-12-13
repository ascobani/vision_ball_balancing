import sys, math, json, numpy as np
sys.path.insert(0, '/home/claude/work')
from simp import Mesh, optimize, compliance
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from shapely.geometry import Polygon, Point, MultiPolygon
from shapely.ops import unary_union
from build import CRANK

h = 0.4
x0, y0, X1, Y1 = -11.0, -11.0, CRANK + 8.0, 11.0
m = Mesh(x0, y0, int(round((X1 - x0) / h)), int(round((Y1 - y0) / h)), h)
ex, ey = m.ex, m.ey
# original outline: hub r10 + pin r7.5 + tangent web
a = math.asin((10 - 7.5) / CRANK)
web = Polygon([(10 * math.sin(a), 10 * math.cos(a)), (CRANK + 7.5 * math.sin(a), 7.5 * math.cos(a)),
               (CRANK + 7.5 * math.sin(a), -7.5 * math.cos(a)), (10 * math.sin(a), -10 * math.cos(a))])
outline = unary_union([Point(0, 0).buffer(10, 128), Point(CRANK, 0).buffer(7.5, 128), web])
inside = np.vectorize(lambda x, y: outline.contains(Point(x, y)))(ex, ey)
rh = np.hypot(ex, ey); rp = np.hypot(ex - CRANK, ey)
passive_void = (~inside) | (rp < 5.0)
passive_solid = inside & ((rh <= 10.0) | ((rp >= 5.0) & (rp <= 7.5)) | ((ex >= 0) & (ex <= 24.0) & (np.abs(ey) <= 4.6)))   # hub, bearing boss, horn arm + screw slot
# boundary conditions: hub clamped by the horn (all nodes r <= 9)
fixed_nodes = m.nodes_where(lambda x, y: np.hypot(x, y) <= 9.0)
fixed = np.concatenate([2 * fixed_nodes, 2 * fixed_nodes + 1])
# loads at the bearing seat (nodes 5.0 <= r <= 5.6 around the pin)
pn = m.nodes_where(lambda x, y: (np.hypot(x - CRANK, y) >= 4.9) & (np.hypot(x - CRANK, y) <= 5.7))
def load(fx, fy):
    f = np.zeros(m.ndof); f[2 * pn] = fx / len(pn); f[2 * pn + 1] = fy / len(pn); return f
# servo stall 0.18 N*m / 45 mm = 4 N perpendicular; axial up to ~6 N (platform weight share + dynamics)
loads = [load(0, 4), load(0, -4), load(6, 0), load(-6, 0)]
T = 4.0
nfree = (~passive_void).sum()
orig_dens = np.where(passive_void, 0.0, 1.0)
c_orig = compliance(m, orig_dens, fixed, loads, thick=T)
design_free = (~passive_void) & (~passive_solid)
VF_DESIGN = 0.60                          # keep 45 % of the web material
volfrac = (passive_solid.sum() + VF_DESIGN * design_free.sum()) / (m.nelx * m.nely)
dens, hist = optimize(m, fixed, loads, volfrac, passive_solid, passive_void, rmin_mm=2.6, thick=T, iters=150)
binary = (dens > 0.5).astype(float); binary[passive_solid] = 1; binary[passive_void] = 0
c_opt = compliance(m, binary, fixed, loads, thick=T)
res = dict(area_orig=float(orig_dens.sum() * h * h), area_opt=float(binary.sum() * h * h),
           compl_orig=c_orig, compl_opt=c_opt)
print(json.dumps(res, indent=1))
np.save('/home/claude/work/to_link2_dens.npy', dens)
# contour -> polygons of material
fig = plt.figure(); cs = plt.contourf(m.ex, m.ey, np.where(passive_solid, 1.0, np.where(passive_void, 0.0, dens)), levels=[0.5, 2]); plt.close(fig)
polys = []
for path in cs.get_paths():
    for ring in path.to_polygons():
        if len(ring) > 3: polys.append(Polygon(ring))
# even-odd fill: build material region
mat = None
for p in sorted(polys, key=lambda p: -p.area):
    mat = p if mat is None else mat.symmetric_difference(p)
mat = mat.buffer(0)
# manufacturability: fill holes < 6 mm^2, drop slivers (open/close by 0.6 mm), smooth
def fill_small(g):
    gs = g.geoms if hasattr(g, 'geoms') else [g]
    return unary_union([Polygon(p.exterior, [i for i in p.interiors if Polygon(i).area > 6.0]) for p in gs])
mat = fill_small(mat).buffer(-0.6).buffer(1.2).buffer(-0.6).simplify(0.08)
mat = unary_union([mat.intersection(outline.buffer(0.01)), Polygon([(0, -4.6), (24, -4.6), (24, 4.6), (0, 4.6)]).intersection(outline)])
import pickle; pickle.dump(mat, open('/home/claude/work/to_link2_poly.pkl', 'wb'))
print('material area from contour', round(mat.area, 1))
# figure
fig, ax = plt.subplots(1, 2, figsize=(13, 3.4))
ax[0].imshow(np.where(passive_void, np.nan, dens).T, origin='lower', extent=(x0, X1, y0, Y1), cmap='Blues', vmin=0, vmax=1)
ax[0].set_title('Link2 — SIMP yoğunluk dağılımı'); ax[0].set_aspect('equal')
for g in (mat.geoms if hasattr(mat, 'geoms') else [mat]):
    xx, yy = g.exterior.xy; ax[1].fill(xx, yy, color='#33aa55')
    for it in g.interiors: xx, yy = it.xy; ax[1].fill(xx, yy, color='white')
ax[1].set_aspect('equal'); ax[1].set_xlim(x0, X1); ax[1].set_ylim(y0, Y1)
ax[1].set_title(f'Optimize profil: alan -%{(1 - res["area_opt"] / res["area_orig"]) * 100:.0f}', fontsize=10)
plt.tight_layout(); plt.savefig('/home/claude/work/to_link2.png', dpi=80)
json.dump(res, open('/home/claude/work/to_link2.json', 'w'))
