"""Utilidades de mallas para generar_bongo.py: leer OBJ, reducir triangulos, normales, piezas simples y escribir OBJ.

Solo numpy. Las mallas son pares (V, F): V (n, 3) vertices y F (m, 3) indices de triangulos, en mm salvo que se diga.
"""
import numpy as np


# --- lectura ---------------------------------------------------------------------------------------------------

def leer_obj(ruta):
    """OBJ de Autodesk (ATF) -> V (mm) y lista de grupos (nombre, material, F). Un grupo nuevo en cada 'g' o 'usemtl'.
    Los vt y vn del archivo se ignoran: generar_bongo.py calcula los suyos."""
    V, grupos, F = [], [], []
    nombre, material = None, None

    def cerrar():
        if nombre is not None and F:
            grupos.append((nombre, material, np.array(F, dtype=np.int64) - 1))

    with open(ruta) as f:
        for ln in f:
            c = ln[:2]
            if c == "v ":
                V.append(ln[2:].split())
            elif c == "f ":
                idx = [int(t.split("/")[0]) for t in ln[2:].split()]
                F.extend((idx[0], idx[k], idx[k + 1]) for k in range(1, len(idx) - 1))
            elif c == "g ":
                cerrar()
                nombre, F = ln[2:].strip(), []
            elif ln.startswith("usemtl"):
                cerrar()
                material, F = ln.split(None, 1)[1].strip(), []
    cerrar()
    return np.array(V, dtype=np.float64), grupos


def sub(V, F):
    """La malla de un grupo con solo sus vertices."""
    usados, inv = np.unique(F, return_inverse=True)
    return V[usados].copy(), inv.reshape(-1, 3)


def unir(mallas):
    Vs, Fs, n = [], [], 0
    for V, F in mallas:
        Vs.append(V)
        Fs.append(F + n)
        n += len(V)
    return (np.vstack(Vs), np.vstack(Fs)) if Vs else (np.zeros((0, 3)), np.zeros((0, 3), np.int64))


# --- reduccion de triangulos -------------------------------------------------------------------------------------

def agrupar(V, F, h):
    """Agrupamiento de vertices en una rejilla de lado h: cada celda pasa a ser un vertice (la media de los suyos).
    Quita los triangulos degenerados y los repetidos."""
    celda = np.floor(V / h).astype(np.int64)
    _, cid = np.unique(celda, axis=0, return_inverse=True)
    cid = cid.ravel()
    n = cid.max() + 1
    Vn = np.zeros((n, 3))
    np.add.at(Vn, cid, V)
    Vn /= np.bincount(cid, minlength=n)[:, None]
    Fn = cid[F]
    ok = (Fn[:, 0] != Fn[:, 1]) & (Fn[:, 1] != Fn[:, 2]) & (Fn[:, 0] != Fn[:, 2])
    Fn = Fn[ok]
    _, unicos = np.unique(np.sort(Fn, axis=1), axis=0, return_index=True)
    Fn = Fn[np.sort(unicos)]
    return sub(Vn, Fn)


def decimar(V, F, max_caras, h_min=0.15, h_max=8.0):
    """Reduce la malla a lo sumo a max_caras triangulos con agrupar(), con la rejilla mas fina que lo consigue."""
    V, F = agrupar(V, F, 1e-4)          # une vertices repetidos (el OBJ los duplica en las aristas)
    if len(F) <= max_caras:
        return V, F
    lo, hi = h_min, h_max
    mejor = agrupar(V, F, hi)
    for _ in range(14):
        h = np.sqrt(lo * hi)
        r = agrupar(V, F, h)
        if len(r[1]) <= max_caras:
            mejor, hi = r, h
        else:
            lo = h
    return mejor


# --- normales ----------------------------------------------------------------------------------------------------

def normales_esquinas(V, F, angulo=35.0):
    """Normal de cada esquina de cada triangulo: la media (por area) de los triangulos del vertice cuya normal no se
    aparta mas de `angulo` grados de la del triangulo. Asi las aristas vivas siguen vivas. -> (m, 3, 3)."""
    a = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])       # 2 x area x normal
    lon = np.linalg.norm(a, axis=1)
    u = a / np.maximum(lon, 1e-12)[:, None]
    cv = F.ravel()
    cf = np.repeat(np.arange(len(F)), 3)
    orden = np.argsort(cv, kind="stable")
    cv_o, cf_o = cv[orden], cf[orden]
    inicio = np.r_[0, np.flatnonzero(np.diff(cv_o)) + 1]
    tam = np.diff(np.r_[inicio, len(cv_o)])
    N = np.zeros((len(cv), 3))
    umbral = np.cos(np.radians(angulo))
    for k in np.unique(tam):
        g = inicio[tam == k]
        idx = g[:, None] + np.arange(k)[None, :]                  # (ng, k) posiciones en el orden
        caras = cf_o[idx]                                         # (ng, k)
        uu, aa = u[caras], a[caras]                               # (ng, k, 3)
        dot = np.einsum("gid,gjd->gij", uu, uu) > umbral          # (ng, k, k)
        suma = np.einsum("gij,gjd->gid", dot.astype(float), aa)   # (ng, k, 3)
        N[orden[idx]] = suma
    N /= np.maximum(np.linalg.norm(N, axis=1), 1e-12)[:, None]
    return N.reshape(-1, 3, 3)


# --- coordenadas de textura ----------------------------------------------------------------------------------------

def uv_cilindro(V, F, centro_xy, eje, z0, z1):
    """UV por esquina alrededor de un eje vertical: u = angulo / 2 pi, v = altura. `eje` = (i, j, k): indices de las
    dos coordenadas del plano y de la altura. Arregla la costura u = 0 / 1."""
    i, j, k = eje
    P = V[F]                                                      # (m, 3, 3)
    u = (np.arctan2(P[..., j] - centro_xy[1], P[..., i] - centro_xy[0]) / (2 * np.pi)) % 1.0
    salto = (u.max(1) - u.min(1)) > 0.5
    u[salto] = np.where(u[salto] < 0.5, u[salto] + 1.0, u[salto])
    v = np.clip((P[..., k] - z0) / (z1 - z0), 0.002, 0.998)     # sin repetir la textura fuera del rango
    return np.stack([u, v], axis=-1)


def uv_plano(V, F, i, j, lo, hi):
    P = V[F]
    return np.stack([(P[..., i] - lo[0]) / (hi[0] - lo[0]), (P[..., j] - lo[1]) / (hi[1] - lo[1])], axis=-1)


# --- piezas simples (mm) ---------------------------------------------------------------------------------------------

def _base_ortonormal(d):
    d = d / np.linalg.norm(d)
    a = np.array([1.0, 0, 0]) if abs(d[0]) < 0.9 else np.array([0, 1.0, 0])
    e1 = np.cross(d, a)
    e1 /= np.linalg.norm(e1)
    return e1, np.cross(d, e1)


def prisma(poligono, p0, p1, e1=None):
    """Extrusion de un poligono convexo (lista de (a, b) en el plano e1, e2) de p0 a p1. Con tapas."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    if e1 is None:
        e1, e2 = _base_ortonormal(d)
    else:
        e1 = np.asarray(e1, float) / np.linalg.norm(e1)
        e2 = np.cross(d / np.linalg.norm(d), e1)
    P = np.asarray(poligono, float)
    n = len(P)
    anillo = P[:, :1] * e1 + P[:, 1:] * e2
    V = np.vstack([p0 + anillo, p1 + anillo, p0 + anillo.mean(0), p1 + anillo.mean(0)])
    F = []
    for a in range(n):
        b = (a + 1) % n
        F += [(a, b, n + b), (a, n + b, n + a)]                   # lado
        F += [(2 * n, b, a), (2 * n + 1, n + a, n + b)]           # tapas
    V, F = V, np.array(F)
    # orientacion hacia fuera: si el volumen sale negativo, se dan la vuelta
    vol = np.einsum("ij,ij->i", V[F[:, 0]], np.cross(V[F[:, 1]], V[F[:, 2]])).sum()
    return (V, F[:, ::-1]) if vol < 0 else (V, F)


def circulo(r, n=32):
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.c_[r * np.cos(t), r * np.sin(t)]


def cilindro(p0, p1, r, n=32):
    return prisma(circulo(r, n), p0, p1)


def caja(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    c = (lo + hi) / 2
    pol = [(lo[0] - c[0], lo[1] - c[1]), (hi[0] - c[0], lo[1] - c[1]), (hi[0] - c[0], hi[1] - c[1]),
           (lo[0] - c[0], hi[1] - c[1])]
    return prisma(pol, [c[0], c[1], lo[2]], [c[0], c[1], hi[2]], e1=[1, 0, 0])


def rectangulo_redondeado(ancho, alto, r_arriba, n=8):
    """Contorno (a, b) de un rectangulo de base en b = 0, con las esquinas de arriba redondeadas."""
    w = ancho / 2
    pts = [(-w, 0.0), (w, 0.0)]
    for cx, t0 in ((w - r_arriba, 0.0), (-w + r_arriba, np.pi / 2)):
        for t in np.linspace(t0, t0 + np.pi / 2, n):
            pts.append((cx + r_arriba * np.cos(t), alto - r_arriba + r_arriba * np.sin(t)))
    return pts


# --- escritura ---------------------------------------------------------------------------------------------------

def escribir_obj(ruta, V, F, escala=0.001, uv=None, mtllib=None, material=None, angulo=35.0, cabecera=""):
    """OBJ con normales por esquina (aristas vivas a mas de `angulo` grados) y, si se da, uv por esquina (m, 3, 2).
    V en mm; se escribe en metros con escala=0.001."""
    N = normales_esquinas(V, F, angulo).reshape(-1, 3)
    Nq, ni = np.unique(np.round(N, 3), axis=0, return_inverse=True)
    ni = ni.ravel().reshape(-1, 3) + 1
    lineas = [f"# {l}" for l in cabecera.splitlines()]
    if mtllib:
        lineas.append(f"mtllib {mtllib}")
    lineas += [f"v {x:.5f} {y:.5f} {z:.5f}" for x, y, z in V * escala]
    if uv is not None:
        Uq, ui = np.unique(np.round(uv.reshape(-1, 2), 4), axis=0, return_inverse=True)
        ui = ui.ravel().reshape(-1, 3) + 1
        lineas += [f"vt {a:.4f} {b:.4f}" for a, b in Uq]
    lineas += [f"vn {a:.3f} {b:.3f} {c:.3f}" for a, b, c in Nq]
    if material:
        lineas.append(f"usemtl {material}")
    Fv = F + 1
    if uv is None:
        lineas += [f"f {a}//{na} {b}//{nb} {c}//{nc}" for (a, b, c), (na, nb, nc) in zip(Fv, ni)]
    else:
        lineas += [f"f {a}/{ta}/{na} {b}/{tb}/{nb} {c}/{tc}/{nc}"
                   for (a, b, c), (ta, tb, tc), (na, nb, nc) in zip(Fv, ui, ni)]
    with open(ruta, "w") as f:
        f.write("\n".join(lineas) + "\n")
