import sys, json, pickle, numpy as np
sys.path.insert(0, '/home/claude/work')
from simp import Mesh, optimize, compliance
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from shapely.geometry import Polygon, box as sbox
from shapely.ops import unary_union

# side profile of the camera arm (x along arm, z up, relative to tray underside), arm width 12 mm
h = 0.5; X0, X1, Z1 = 13.0, 100.0, 50.0; T = 12.0
m = Mesh(X0, 0.0, int(round((X1 - X0) / h)), int(round(Z1 / h)), h)
ex, ez = m.ex, m.ey
passive_solid = (ex > X1 - 4) | ((ex < X0 + 6) & (ez < 4.0))
passive_void = np.zeros_like(passive_solid)
fixed_n = m.nodes_where(lambda x, z: x > X1 - 1e-6)
fixed = np.concatenate([2 * fixed_n, 2 * fixed_n + 1])
tip = m.nodes_where(lambda x, z: (x < X0 + 2.01) & (z < 3.01))
def load(fx, fz):
    f = np.zeros(m.ndof); f[2 * tip] = fx / len(tip); f[2 * tip + 1] = fz / len(tip); return f
loads = [load(0, -2.0), load(1.0, 0), load(-1.0, 0)]      # tray+XIAO weight with margin, and fore/aft shake
# previous design (bar 10 mm tall, 14 wide + two 4 mm gussets) as an equivalent-thickness density map
bar = ez < 10.0
gus = (ez >= 10.0) & (ez <= 10.0 + (ex - 55.0) * (40.0 / 45.0)) & (ex >= 55.0)
t_old = np.where(bar, 14.0, np.where(gus, 8.0, 0.0)); t_old[ex > X1 - 4] = 14.0
dens_old = (t_old / T) ** (1 / 3.0)
c_old = compliance(m, dens_old, fixed, loads, thick=T)
vol_old = float((t_old * h * h).sum())
VF = 0.85 * vol_old / (T * m.nelx * m.nely * h * h)          # 15 % less material than before
dens, hist = optimize(m, fixed, loads, VF, passive_solid, passive_void, rmin_mm=2.5, thick=T, iters=160)
fig = plt.figure(); cs = plt.contourf(ex, ez, np.where(passive_solid, 1.0, dens), levels=[0.5, 2]); plt.close(fig)
polys = [Polygon(r) for p in cs.get_paths() for r in p.to_polygons() if len(r) > 3]
mat = None
for p in sorted(polys, key=lambda p: -p.area): mat = p if mat is None else mat.symmetric_difference(p)
gs = mat.buffer(0)
gs = unary_union([Polygon(p.exterior, [i for i in p.interiors if Polygon(i).area > 8]) for p in (gs.geoms if hasattr(gs, 'geoms') else [gs])])
mat = gs.buffer(-0.7).buffer(1.4).buffer(-0.7).simplify(0.1).intersection(sbox(X0, 0, X1 + 0.01, Z1))
mat = unary_union([mat, sbox(X1 - 4, 0, X1 + 0.01, Z1), sbox(X0, 0, X0 + 6, 4)])
# evaluate the thresholded design
binary = np.vectorize(lambda x, z: mat.contains(__import__('shapely').geometry.Point(x, z)))(ex, ez).astype(float)
c_new = compliance(m, binary, fixed, loads, thick=T)
res = dict(vol_old=vol_old, vol_new=float(binary.sum() * h * h * T), compl_old=c_old, compl_new=c_new)
print(json.dumps(res, indent=1))
pickle.dump(mat, open('/home/claude/work/to_cam_poly.pkl', 'wb')); json.dump(res, open('/home/claude/work/to_cam.json', 'w'))
fig, ax = plt.subplots(1, 3, figsize=(16, 3.6))
ax[0].imshow(t_old.T, origin='lower', extent=(X0, X1, 0, Z1), cmap='Reds', vmin=0, vmax=14); ax[0].set_title('Önceki kol (yandan, kalınlık)')
ax[1].imshow(dens.T, origin='lower', extent=(X0, X1, 0, Z1), cmap='Blues', vmin=0, vmax=1); ax[1].set_title('SIMP yoğunluk')
for g in (mat.geoms if hasattr(mat, 'geoms') else [mat]):
    xx, yy = g.exterior.xy; ax[2].fill(xx, yy, color='#dd5555')
    for it in g.interiors: xx, yy = it.xy; ax[2].fill(xx, yy, color='white')
sag_old, sag_new = c_old[0] / 2.0, c_new[0] / 2.0
ax[2].set_title(f'Optimize kol: malzeme -%{(1 - res["vol_new"] / vol_old) * 100:.0f}, uç sehimi {sag_old*1000:.1f}→{sag_new*1000:.1f} µm', fontsize=9)
for a in ax: a.set_aspect('equal'); a.set_xlim(X0, X1); a.set_ylim(0, Z1)
plt.tight_layout(); plt.savefig('/home/claude/work/to_cam.png', dpi=80)
