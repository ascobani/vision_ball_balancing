"""2D SIMP topology optimisation (compliance, multiple load cases), plane stress Q4, OC update,
density filter.  Units: mm, N, MPa.  Based on the classic 88-line formulation (Andreassen et al.)."""
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve

def ke_q4(nu=0.35):
    k = np.array([1/2-nu/6, 1/8+nu/8, -1/4-nu/12, -1/8+3*nu/8, -1/4+nu/12, -1/8-nu/8, nu/6, 1/8-3*nu/8])
    KE = 1/(1-nu**2)*np.array([
        [k[0], k[1], k[2], k[3], k[4], k[5], k[6], k[7]],
        [k[1], k[0], k[7], k[6], k[5], k[4], k[3], k[2]],
        [k[2], k[7], k[0], k[5], k[6], k[3], k[4], k[1]],
        [k[3], k[6], k[5], k[0], k[7], k[2], k[1], k[4]],
        [k[4], k[5], k[6], k[7], k[0], k[1], k[2], k[3]],
        [k[5], k[4], k[3], k[2], k[1], k[0], k[7], k[6]],
        [k[6], k[3], k[4], k[1], k[2], k[7], k[0], k[5]],
        [k[7], k[2], k[1], k[4], k[3], k[6], k[5], k[0]]])
    return KE

class Mesh:
    """nelx x nely elements of size h; origin (x0, y0) at bottom-left; element (i,j): x index i, y index j"""
    def __init__(s, x0, y0, nelx, nely, h):
        s.x0, s.y0, s.nelx, s.nely, s.h = x0, y0, nelx, nely, h
        s.ndof = 2 * (nelx + 1) * (nely + 1)
        i, j = np.meshgrid(np.arange(nelx), np.arange(nely), indexing='ij')
        s.ex = x0 + (i + 0.5) * h; s.ey = y0 + (j + 0.5) * h          # element centres, shape (nelx, nely)
        n1 = (nely + 1) * i + j; n2 = (nely + 1) * (i + 1) + j         # node numbering column-wise, y fastest
        edof = np.stack([2*n1, 2*n1+1, 2*n2, 2*n2+1, 2*n2+2, 2*n2+3, 2*n1+2, 2*n1+3], -1)
        s.edof = edof.reshape(-1, 8)
        s.iK = np.kron(s.edof, np.ones((8, 1))).flatten(); s.jK = np.kron(s.edof, np.ones((1, 8))).flatten()
        ni, nj = np.meshgrid(np.arange(nelx + 1), np.arange(nely + 1), indexing='ij')
        s.nx = x0 + ni * h; s.ny = y0 + nj * h                         # node coords (nelx+1, nely+1)
    def node(s, i, j): return (s.nely + 1) * i + j
    def nodes_where(s, mask_fn):
        m = mask_fn(s.nx, s.ny); ii, jj = np.nonzero(m); return (s.nely + 1) * ii + jj

def density_filter(mesh, rmin):
    nelx, nely = mesh.nelx, mesh.nely; r = int(np.ceil(rmin))
    rows, cols, vals = [], [], []
    for i in range(nelx):
        for j in range(nely):
            e = i * nely + j
            for k in range(max(i - r + 1, 0), min(i + r, nelx)):
                for l in range(max(j - r + 1, 0), min(j + r, nely)):
                    w = max(0, rmin - np.hypot(i - k, j - l))
                    if w > 0: rows.append(e); cols.append(k * nely + l); vals.append(w)
    H = coo_matrix((vals, (rows, cols)), shape=(nelx * nely, nelx * nely)).tocsc()
    return H, np.asarray(H.sum(1)).flatten()

def optimize(mesh, fixed, loads, volfrac, passive_solid, passive_void, penal=3.0, rmin_mm=1.5, E0=3500.0, Emin=1e-6,
             thick=1.0, iters=120, move=0.2, verbose=True):
    """loads: list of dense force vectors (one per load case). passive masks: (nelx, nely) booleans."""
    nel = mesh.nelx * mesh.nely
    KE = ke_q4() * thick
    ps = passive_solid.flatten(); pv = passive_void.flatten()
    free_el = ~(ps | pv)
    x = np.full(nel, volfrac); x[ps] = 1.0; x[pv] = 0.0
    H, Hs = density_filter(mesh, rmin_mm / mesh.h)
    free = np.setdiff1d(np.arange(mesh.ndof), fixed)
    xPhys = x.copy(); hist = []
    target = volfrac * nel
    for it in range(iters):
        sK = ((KE.flatten()[None]).T * (Emin + xPhys ** penal * (E0 - Emin))).flatten(order='F')
        K = coo_matrix((sK, (mesh.iK, mesh.jK)), shape=(mesh.ndof, mesh.ndof)).tocsc()
        K = K[free, :][:, free]
        c = 0; dc = np.zeros(nel)
        for f in loads:
            u = np.zeros(mesh.ndof); u[free] = spsolve(K, f[free])
            ue = u[mesh.edof]
            ce = np.einsum('ij,jk,ik->i', ue, KE, ue)
            c += ((Emin + xPhys ** penal * (E0 - Emin)) * ce).sum()
            dc += -penal * xPhys ** (penal - 1) * (E0 - Emin) * ce
        dv = np.ones(nel)
        dc = np.asarray(H * (dc[:, None] / Hs[:, None])).flatten(); dv = np.asarray(H * (dv[:, None] / Hs[:, None])).flatten()
        l1, l2 = 0.0, 1e9
        while (l2 - l1) / (l1 + l2 + 1e-30) > 1e-4:
            lm = 0.5 * (l1 + l2)
            xn = np.clip(x * np.sqrt(np.maximum(-dc, 0) / dv / lm), np.maximum(0, x - move), np.minimum(1, x + move))
            xn[ps] = 1.0; xn[pv] = 0.0
            xP = np.asarray(H * xn[:, None]).flatten() / Hs; xP[ps] = 1.0; xP[pv] = 0.0
            if xP.sum() > target: l1 = lm
            else: l2 = lm
        change = np.abs(xn - x).max(); x = xn; xPhys = xP
        hist.append(c)
        if verbose and it % 10 == 0: print(f'  it {it:3d}  compliance {c:10.4f}  vol {xPhys.mean():.3f}  change {change:.3f}')
        if change < 0.01 and it > 30: break
    return xPhys.reshape(mesh.nelx, mesh.nely), hist

def compliance(mesh, dens, fixed, loads, E0=3500.0, Emin=1e-6, thick=1.0, penal=3.0):
    KE = ke_q4() * thick; xPhys = dens.flatten()
    sK = ((KE.flatten()[None]).T * (Emin + xPhys ** penal * (E0 - Emin))).flatten(order='F')
    K = coo_matrix((sK, (mesh.iK, mesh.jK)), shape=(mesh.ndof, mesh.ndof)).tocsc()
    free = np.setdiff1d(np.arange(mesh.ndof), fixed); K = K[free, :][:, free]
    out = []
    for f in loads:
        u = np.zeros(mesh.ndof); u[free] = spsolve(K, f[free]); out.append(float(f @ u))
    return out
