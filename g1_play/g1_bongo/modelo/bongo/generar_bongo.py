#!/usr/bin/env python3
"""Genera el modelo del bongo con su stand, ajustado al real del laboratorio: mallas, texturas, URDF y MJCF.

    python3 modelo/bongo/generar_bongo.py [--origen "~/Documents/G1 Bongos"]

Parte de los modelos 3D de Autodesk en --origen (mm, Y hacia arriba): "bongo_stand_assembly/Bongo Stand Assy.obj"
(el stand montado, con todas sus piezas en un mismo marco) y "bongo/bongo.obj". Los originales pesan hasta 160 MB y
no van al repo: aqui quedan reducidos (agrupando vertices, mallas.py).

Eslabones (marcos en el URDF y en el MJCF; x hacia el robot, z arriba, y a lo largo de la linea entre tambores):
  bongo_base   tripode, tubo exterior y abrazadera de altura. Origen en el suelo, en el eje del tubo.
  bongo_link2  tubo interior y la mitad de la rotula que va en el. Origen en el eje de giro de la rotula.
               junta bongo_altura (prismatica, z): 0 = 47 mm del soporte al eje; hasta 0.30 m.
  bongo_link3  la otra mitad de la rotula con su acople, el tubo vertical, la U y el perno de empuje.
               junta bongo_inclinacion (rotacional, y): 0 = tubo vertical y parches horizontales; positivo inclina
               los parches hacia +x (hacia el robot), hasta 90 grados; hacia el otro lado, hasta -21.
  bongo        los dos tambores y su union. Origen en la cara de abajo de la union, que se apoya en la base de la U.
               Tambor grande en +y, pequeño en -y.

Medidas del real (mm), con el link2 en 0 y el link3 en 0 grados (2026-12-02):
  suelo -> parte baja del tubo 96; -> soporte (arriba de la abrazadera) 538; -> eje de giro 47; -> base de la U 151;
  -> parte superior del bongo 145. Total 977. Del eje al centro del tubo del link3: 35. U: 61 por dentro y 90 de alto.
  Union del bongo: 42 de ancho. Aro superior negro: 20 de alto; el parche sobresale 15 (pequeño) y 12.5 (grande).
Cambios sobre los modelos:
  - Base: estirada en vertical por tramos para dar 96 y 538 (el modelo daba 91.2 y 515.9). La abrazadera, rigida.
  - Link3: la varilla inclinada con la aleta se cambia por un tubo vertical de 3/4", una U de pletina (30 x 4 mm) y un
    perno en T con su placa, como en bongo_stand_upper.jpeg. El acople se acerca al eje: de 41 a 35 mm.
  - Bongo: la union pasa de 47.6 a 42 mm de ancho. Los tambores del modelo eran 34 mm mas bajos que los reales: se
    estiran en vertical entre el aro inferior y las orejas del aro superior (de la parte baja de la union al parche,
    111 -> 145 mm), y el aro superior y el parche se ajustan a 20 y 15 / 12.5 mm. Los diametros no cambian.
  - Orientacion: la rotula y el tripode como en el ensamble (la pata suelta del tripode hacia -x, lejos del robot).
  - El acople queda a -x del eje, y el perno en el brazo de la U de ese lado; la union, empujada contra el brazo
    de +x (el del robot), como en bongo_adjustment.jpeg.
Colores de las fotos: stand cromado con las patas de goma negra; tambores de madera roja oscurecida arriba y abajo,
parches de cuero crudo, aros y soportes negros, ganchos y tuercas cromados con capuchones negros.
Masas: estimadas (no se han pesado).
"""
import argparse, os, sys, time
import xml.etree.ElementTree as ET
import numpy as np
from PIL import Image, ImageFilter

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import mallas as M  # noqa: E402

ORIGEN = os.path.expanduser("~/Documents/G1 Bongos")
DIR_MALLAS = os.path.join(AQUI, "mallas")
DIR_TEXTURAS = os.path.join(AQUI, "texturas")
# el MJCF va junto a escena.xml: MuJoCo no resuelve bien las rutas de un include en una subcarpeta si la escena se
# carga con una ruta relativa
MJCF = os.path.join(os.path.dirname(AQUI), "bongo_stand.xml")

# --- medidas del real (mm) -----------------------------------------------------------------------------------------
PISO_A_TUBO = 96.0
TUBO_A_SOPORTE = 538.0
SOPORTE_A_EJE = 47.0
EJE_A_U = 151.0                 # a la cara de arriba de la base de la U
EJE_A_TUBO3 = 35.0
U_INTERIOR, U_ALTO, U_ANCHO, U_ESPESOR = 61.0, 90.0, 30.0, 4.0
UNION_A_PARCHE = 145.0
UNION_ANCHO = 42.0
ARO_ALTO = 20.0
PARCHE_SOBRE_ARO = {"grande": 12.5, "pequeno": 15.0}
TUBO3_D = 19.05                 # tubo del link3, 3/4"
PERNO_SOBRE_U = 37.0            # altura del perno en T sobre la base de la U (foto)
CARRERA = (0.0, 0.30)           # m
INCLINACION = (-21.0, 90.0)     # grados
MASAS = {"bongo_base": 3.0, "bongo_link2": 0.6, "bongo_link3": 0.45, "bongo": 3.0}   # kg, ESTIMADAS

# --- piezas del ensamble del stand, por grupo del OBJ ---------------------------------------------------------------
GOMA = {"Solid1:16", "Solid1:17", "Solid1:18"}                    # las 3 patas de goma
PLASTICO = {"Solid1:2"}                                           # casquillo dentro del tubo exterior
LINK2 = {"Solid1:15", "Solid1:19", "Solid1:20", "Solid1:22", "Solid1:23", "Solid1:27"}
LINK3 = {"Solid1:21", "Solid1:24"}
FUERA = {"Solid1:26", "Solid2:6", "Solid1:25", "Solid2:7"}         # varilla inclinada y aleta: se cambian
EJE_ROTULA = "Solid1:22"        # perno de la rotula: su eje es el de giro
ABRAZADERA = "Solid1:1"         # abrazadera de altura: su parte de arriba es el "soporte"
VARILLA = "Solid1:26"

# --- piezas del bongo, por material del OBJ ---------------------------------------------------------------------------
BONGO = {"255,255,255": "union", "198,193,188": "varillas", "255,255,255_1": "cuerpo", "255,255,255_2": "cuerpo",
         "255,255,255_3": "parche", "255,255,255_4": "parche", "163,170,173": "aro", "163,170,173_4": "aro",
         "163,170,173_1": "aro_inf", "163,170,173_5": "aro_inf", "163,170,173_2": "soporte",
         "255,242,232": "tuerca", "163,170,173_3": "gancho"}

# --- materiales: rgba, y en MuJoCo specular, shininess, reflectance y textura ------------------------------------------
MATERIALES = {
    "cromo":    ((0.72, 0.73, 0.75, 1), 0.9, 0.9, 0.2, None),
    "goma":     ((0.05, 0.05, 0.05, 1), 0.10, 0.10, 0.0, None),
    "negro":    ((0.06, 0.06, 0.06, 1), 0.35, 0.40, 0.0, None),
    "plastico": ((0.10, 0.10, 0.10, 1), 0.30, 0.30, 0.0, None),
    "madera":   ((0.55, 0.10, 0.08, 1), 0.40, 0.60, 0.0, "madera.png"),
    "union":    ((0.30, 0.06, 0.05, 1), 0.40, 0.60, 0.0, "madera_union.png"),
    "parche":   ((0.80, 0.70, 0.53, 1), 0.10, 0.20, 0.0, "cuero.png"),
}


def tramos(y, xs, ys):
    """Lineal a trozos por (xs, ys) y con pendiente 1 fuera de ellos."""
    y = np.asarray(y, float)
    r = np.interp(y, xs, ys)
    r = np.where(y < xs[0], ys[0] + (y - xs[0]), r)
    return np.where(y > xs[-1], ys[-1] + (y - xs[-1]), r)


def max_caras(V):
    """Triangulos que se dejan a una pieza segun su tamaño."""
    diag = np.linalg.norm(V.max(0) - V.min(0))
    return int(np.clip(10 * diag, 300, 3000))


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


# ======================================================================================================================
# stand
# ======================================================================================================================

def stand(origen):
    V, grupos = M.leer_obj(os.path.join(origen, "bongo_stand_assembly", "Bongo Stand Assy.obj"))
    def puntos(n):
        return np.vstack([V[np.unique(F)] for g, _, F in grupos if g == n])

    perno = puntos(EJE_ROTULA)
    y_eje = perno[:, 1].mean()
    abr = puntos(ABRAZADERA)
    y_abr0, y_abr1 = abr[:, 1].min(), abr[:, 1].max()
    base_y = np.vstack([V[np.unique(F)] for g, _, F in grupos if g not in LINK2 | LINK3 | FUERA])[:, 1]
    y_piso = base_y.min()
    # tramos de la base: suelo, parte baja del tubo (Y = 0), abrazadera (rigida) y soporte
    z_soporte = PISO_A_TUBO + TUBO_A_SOPORTE
    xs = [y_piso, 0.0, y_abr0, y_abr1]
    ys = [0.0, PISO_A_TUBO, z_soporte - (y_abr1 - y_abr0), z_soporte]

    def a_stand(P):                      # ensamble -> marco del stand (sin la altura): x = -Z, y = -X, z = Y
        return np.c_[-P[:, 2], -P[:, 0], P[:, 1]]

    # link3: angulo de la varilla del ensamble, para dejar el acople vertical
    var = a_stand(puntos(VARILLA))
    c = var.mean(0)
    d = np.linalg.svd(var - c)[2][0]
    d = d if d[2] > 0 else -d
    giro = -np.arctan2(d[0], d[2])       # rotar sobre y para llevar la varilla a la vertical
    R3 = rot_y(giro)

    piezas = {}                          # (eslabon, material) -> lista de (V, F)
    for g, mat, F in grupos:
        if g in FUERA:
            continue
        Vg, Fg = M.sub(V, F)
        P = a_stand(Vg)
        if g in LINK2:
            esl, P = "bongo_link2", P - [0, 0, y_eje]
        elif g in LINK3:
            esl, P = "bongo_link3", (P - [0, 0, y_eje]) @ R3.T
        else:
            esl = "bongo_base"
            P[:, 2] = tramos(P[:, 2], xs, ys)
        material = "goma" if g in GOMA else "plastico" if g in PLASTICO else "cromo"
        piezas.setdefault((esl, material), []).append((P, Fg))

    # acople del link3: centro (en z = 0) y desplazamiento hasta 35 mm del eje
    hub = np.vstack([P for P, _ in piezas[("bongo_link3", "cromo")]])
    zona = hub[(hub[:, 0] < -24) & (np.abs(hub[:, 2]) < 8)]
    xc, yc = (zona[:, 0].min() + zona[:, 0].max()) / 2, (zona[:, 1].min() + zona[:, 1].max()) / 2
    r_acople = (zona[:, 0].max() - zona[:, 0].min()) / 2
    dx = -EJE_A_TUBO3 - xc
    acople = hub[hub[:, 0] < -24]
    z_acople = (acople[:, 2].min(), acople[:, 2].max())
    for i, (P, F) in enumerate(piezas[("bongo_link3", "cromo")]):
        P = P.copy()
        P[P[:, 0] < -24, 0] += dx        # el acople entero, rigido; la rotula no se toca
        piezas[("bongo_link3", "cromo")][i] = (P, F)

    info = dict(y_eje=y_eje, z_eje0=z_soporte + SOPORTE_A_EJE, giro_acople=np.degrees(giro),
                acople_x_modelo=xc, acople_y=yc, r_acople=r_acople, z_acople=z_acople, base_tramos=(xs, ys))
    return piezas, info


def link3_nuevo(info):
    """Tubo, U y perno en T del link3 (mm, marco del link3)."""
    x0, y0 = -EJE_A_TUBO3, info["acople_y"]
    zu = EJE_A_U
    t, w = U_ESPESOR, U_ANCHO
    xi0, xi1 = x0 - U_INTERIOR / 2, x0 + U_INTERIOR / 2           # caras de dentro de los brazos
    cromo, negro = [], []
    cromo.append(M.cilindro([x0, y0, info["z_acople"][0] + 2], [x0, y0, zu - t], TUBO3_D / 2))
    cromo.append(M.caja([xi0 - t, y0 - w / 2, zu - t], [xi1 + t, y0 + w / 2, zu]))      # base de la U
    brazo = M.rectangulo_redondeado(w, U_ALTO + t, 10.0)
    for xa, xb in ((xi0 - t, xi0), (xi1, xi1 + t)):                                    # brazos, en el plano y-z
        cromo.append(M.prisma(brazo, [xa, y0, zu - t], [xb, y0, zu - t], e1=[0, 1, 0]))
    # perno en T en el brazo de -x: varilla M8, tuerca, mango y placa contra la union
    zp = zu + PERNO_SOBRE_U
    x_placa = xi1 - UNION_ANCHO                                    # cara de la union del lado del perno
    cromo.append(M.cilindro([xi0 - t - 28, y0, zp], [x_placa - 4, y0, zp], 4.0, 16))
    cromo.append(M.prisma(M.circulo(7.5, 6), [xi0 - t - 7, y0, zp], [xi0 - t, y0, zp]))    # tuerca
    cromo.append(M.cilindro([xi0 - t - 30, y0, zp - 20], [xi0 - t - 30, y0, zp + 20], 3.5, 16))   # mango
    cromo.append(M.cilindro([xi0 - t - 34, y0, zp], [xi0 - t - 26, y0, zp], 5.0, 16))
    negro.append(M.cilindro([x_placa - 4, y0, zp], [x_placa, y0, zp], 9.0, 24))           # placa
    union_x = (x_placa + xi1) / 2
    return cromo, negro, dict(union_x=union_x, perno_z=zp, x_placa=x_placa, u=(xi0, xi1))


# ======================================================================================================================
# bongo
# ======================================================================================================================

def bongo(origen):
    V, grupos = M.leer_obj(os.path.join(origen, "bongo", "bongo.obj"))
    clase = [(BONGO[m], g, F) for g, m, F in grupos]
    union = np.vstack([V[np.unique(F)] for c, _, F in clase if c == "union"])
    y_union = union[:, 1].min()
    k_ancho = UNION_ANCHO / (union[:, 2].max() - union[:, 2].min())

    # medidas de cada tambor en el modelo (lado: signo de X)
    tambores = {}
    for lado, s in (("grande", 1), ("pequeno", -1)):
        def de(c):
            return np.vstack([V[np.unique(F)] for cc, _, F in clase if cc == c and s * V[np.unique(F)][:, 0].mean() > 0])
        parche, aro, aro_inf = de("parche"), de("aro"), de("aro_inf")
        cx = (aro[:, 0].min() + aro[:, 0].max()) / 2
        ang = np.degrees(np.arctan2(aro[:, 2], aro[:, 0] - cx))
        minimos = [aro[(ang >= a) & (ang < a + 10), 1].min() for a in range(-180, 180, 10)]
        y_aro0 = float(np.median(minimos))         # parte baja del aro (fuera de las orejas)
        y_aro1 = aro[:, 1].max()
        y_parche = parche[:, 1].max()
        y_orejas = aro[:, 1].min()
        y_a = aro_inf[:, 1].max() + 7               # el estiramiento, entre el aro inferior...
        y_b = y_orejas - 3                          # ...y las orejas del aro superior
        p = PARCHE_SOBRE_ARO[lado]
        s_ = (y_union + UNION_A_PARCHE) - (y_aro0 + ARO_ALTO + p)
        xs = [y_a, y_b, y_aro0, y_aro1, y_parche]
        ys = [y_a, y_b + s_, y_aro0 + s_, y_aro0 + s_ + ARO_ALTO, y_aro0 + s_ + ARO_ALTO + p]
        r_parche = np.percentile(np.hypot(parche[:, 0] - cx, parche[:, 2])[parche[:, 1] > y_parche - 3], 5)
        anillo = aro[:, 1] > y_aro0 + 1
        r = np.hypot(aro[anillo, 0] - cx, aro[anillo, 2])
        r_aro = float(np.median([r[(ang[anillo] >= a) & (ang[anillo] < a + 10)].max() for a in range(-180, 180, 10)]))
        tambores[lado] = dict(cx=cx, xs=xs, ys=ys, r_parche=r_parche, r_aro=r_aro,
                              z_visible=(aro_inf[:, 1].max() - y_union, ys[2] - y_union),
                              altura_modelo=y_parche - aro_inf[:, 1].min(), estira=(ys[1] - ys[0]) / (xs[1] - xs[0]))

    piezas = {}                                   # material -> lista de (V, F, uv o None)
    y_tapon = None
    for c, g, F in clase:
        Vg, Fg = M.sub(V, F)
        P = Vg.copy()
        if c == "union":
            P[:, 2] *= k_ancho
        elif c != "varillas":
            t = tambores["grande" if P[:, 0].mean() > 0 else "pequeno"]
            P[:, 1] = tramos(P[:, 1], t["xs"], t["ys"])
        # marco del bongo: x = Z, y = X, z = Y - parte baja de la union
        P = np.c_[P[:, 2], P[:, 0], P[:, 1] - y_union]
        P, Fg = M.decimar(P, Fg, 6000 if c == "cuerpo" else max_caras(P))
        uv = None
        if c in ("cuerpo", "parche"):
            t = tambores["grande" if P[:, 1].mean() > 0 else "pequeno"]
            if c == "cuerpo":
                uv = M.uv_cilindro(P, Fg, (0.0, t["cx"]), (0, 1, 2), *t["z_visible"])
            else:
                R = t["r_aro"]
                uv = M.uv_plano(P, Fg, 0, 1, (-R, t["cx"] - R), (R, t["cx"] + R))
        elif c == "union":
            uv = M.uv_plano(P, Fg, 1, 2, (P[:, 1].min(), P[:, 2].min()), (P[:, 1].max(), P[:, 2].max()))
        if c == "gancho":                         # la punta roscada, bajo la tuerca: capuchon de goma negro
            tuercas = np.vstack([V[np.unique(FF)] for cc, _, FF in clase if cc == "tuerca"])
            y_tapon = tuercas[:, 1].min() - y_union - 1.0
            bajo = P[Fg].mean(1)[:, 2] < y_tapon
            piezas.setdefault("goma", []).append((*M.sub(P, Fg[bajo]), None))
            P, Fg = M.sub(P, Fg[~bajo])
        material = {"union": "union", "cuerpo": "madera", "parche": "parche", "aro": "negro", "aro_inf": "negro",
                    "soporte": "negro", "gancho": "cromo", "tuerca": "cromo", "varillas": "cromo"}[c]
        piezas.setdefault(material, []).append((P, Fg, uv))
    for t in tambores.values():                   # al marco del bongo
        t["centro"] = np.array([0.0, t["cx"], UNION_A_PARCHE])
    info = dict(y_union=y_union, k_ancho=k_ancho, union=(union[:, 0].min(), union[:, 0].max(),
                union[:, 1].max() - y_union), tambores=tambores)
    return piezas, info


# ======================================================================================================================
# texturas
# ======================================================================================================================

def ruido(h, w, sigma, semilla):
    rng = np.random.default_rng(semilla)
    im = Image.fromarray((rng.random((h, w)) * 255).astype(np.uint8)).filter(ImageFilter.GaussianBlur(sigma))
    a = np.asarray(im, float)
    return (a - a.min()) / max(a.max() - a.min(), 1e-9)


def texturas():
    os.makedirs(DIR_TEXTURAS, exist_ok=True)
    # madera de los tambores: u alrededor (1024), v a lo alto (512; fila 0 = arriba del tambor)
    H, W = 512, 1024
    v = np.linspace(1, 0, H)[:, None]
    vetas = ruido(1, W * 4, 1.5, 1)[0]
    vetas = np.interp(np.linspace(0, 1, W), np.linspace(0, 1, W * 4), vetas)[None, :]
    ondas = ruido(H, W, 25, 2) * 0.03
    u = (np.linspace(0, 1, W)[None, :] + ondas) % 1
    veta = np.interp(u, np.linspace(0, 1, W), vetas[0])
    def paso(a, b, x):
        x = np.clip((x - a) / (b - a), 0, 1)
        return x * x * (3 - 2 * x)
    # v = 0 en el aro inferior y 1 en el superior: negro abajo, rojo vivo en el centro, rojo oscuro arriba
    brillo = paso(0.05, 0.45, v) * (1 - 0.6 * paso(0.65, 1.0, v))
    oscuro = np.array([0.07, 0.015, 0.015])
    rojo = np.array([0.80, 0.11, 0.09])
    col = oscuro + (rojo - oscuro) * brillo[..., None]
    col = col * (0.75 + 0.45 * veta[..., None])
    claro = np.clip((veta - 0.78) / 0.22, 0, 1)[..., None] * brillo[..., None] * 0.5
    col = col + claro * (np.array([0.95, 0.55, 0.50]) - col)
    Image.fromarray((np.clip(col, 0, 1) * 255).astype(np.uint8)).save(os.path.join(DIR_TEXTURAS, "madera.png"))
    # madera de la union: mas oscura, vetas a lo largo
    H, W = 256, 512
    veta = ruido(H // 16, W, 2, 3)
    veta = np.asarray(Image.fromarray((veta * 255).astype(np.uint8)).resize((W, H), Image.BICUBIC), float) / 255
    col = np.array([0.30, 0.05, 0.04]) * (0.7 + 0.6 * veta[..., None])
    Image.fromarray((np.clip(col, 0, 1) * 255).astype(np.uint8)).save(os.path.join(DIR_TEXTURAS, "madera_union.png"))
    # cuero crudo de los parches: beige con manchas y fibras, mas claro en el borde
    N = 512
    manchas = ruido(N, N, 18, 4)
    fibras = ruido(N, N, 0.8, 5)
    yy, xx = np.mgrid[-1:1:N * 1j, -1:1:N * 1j]
    r = np.hypot(xx, yy)
    base = np.array([0.80, 0.70, 0.52])
    col = base * (0.88 + 0.18 * manchas[..., None] + 0.08 * (fibras[..., None] - 0.5))
    borde = np.clip((r - 0.86) / 0.06, 0, 1)[..., None]
    col = col + borde * (np.array([0.90, 0.84, 0.72]) - col)
    Image.fromarray((np.clip(col, 0, 1) * 255).astype(np.uint8)).save(os.path.join(DIR_TEXTURAS, "cuero.png"))


# ======================================================================================================================
# colisiones (las mismas en el URDF y en el MJCF): (eslabon, nombre, tipo, centro mm, eje, medidas mm)
#   cylinder: (radio, largo); box: (lx, ly, lz); sphere: (radio,)
# ======================================================================================================================

def colisiones(info_s, info_l3, info_b):
    yc = info_s["acople_y"]
    x0 = -EJE_A_TUBO3
    xi0, xi1 = info_l3["u"]
    t, w = U_ESPESOR, U_ANCHO
    zt0 = PISO_A_TUBO
    zt1 = tramos(495.3, *info_s["base_tramos"])
    zs = PISO_A_TUBO + TUBO_A_SOPORTE
    c = [("bongo_base", "stand_tubo", "cylinder", (0, 0, (zt0 + zt1) / 2), "z", (15.9, zt1 - zt0)),
         ("bongo_base", "stand_abrazadera", "cylinder", (0, 0, zs - 25.4), "z", (23.5, 50.8)),
         ("bongo_link2", "stand_tubo_interior", "cylinder", (0, 0, -252.4), "z", (12.7, 444.5)),
         ("bongo_link2", "stand_rotula", "sphere", (0, 0, 0), "z", (22.0,)),
         ("bongo_link3", "stand_acople", "cylinder", (x0, yc, sum(info_s["z_acople"]) / 2), "z",
          (info_s["r_acople"], info_s["z_acople"][1] - info_s["z_acople"][0])),
         ("bongo_link3", "stand_tubo_u", "cylinder", (x0, yc, (info_s["z_acople"][1] + EJE_A_U - t) / 2), "z",
          (TUBO3_D / 2, EJE_A_U - t - info_s["z_acople"][1])),
         ("bongo_link3", "stand_u_base", "box", ((xi0 + xi1) / 2, yc, EJE_A_U - t / 2), "z",
          (xi1 - xi0 + 2 * t, w, t)),
         ("bongo_link3", "stand_u_brazo_perno", "box", (xi0 - t / 2, yc, EJE_A_U + U_ALTO / 2 - t / 2), "z",
          (t, w, U_ALTO + t)),
         ("bongo_link3", "stand_u_brazo", "box", (xi1 + t / 2, yc, EJE_A_U + U_ALTO / 2 - t / 2), "z",
          (t, w, U_ALTO + t)),
         ("bongo_link3", "stand_perno", "cylinder", ((xi0 - t - 34 + info_l3["x_placa"]) / 2, yc, info_l3["perno_z"]),
          "x", (5.0, info_l3["x_placa"] - (xi0 - t - 34)))]
    ux0, ux1, uh = info_b["union"]
    c.append(("bongo", "union_bongo", "box", (0, (ux0 + ux1) / 2, uh / 2), "z", (UNION_ANCHO, ux1 - ux0, uh)))
    for lado, tb in info_b["tambores"].items():
        p = PARCHE_SOBRE_ARO[lado]
        z_aro1 = UNION_A_PARCHE - p
        z_fondo = tb["xs"][0] - info_b["y_union"] - 25.0     # aprox. parte baja del aro inferior
        c.append(("bongo", f"parche_{lado}", "cylinder", (0, tb["cx"], UNION_A_PARCHE - 5), "z", (tb["r_parche"], 10)))
        c.append(("bongo", f"tambor_{lado}", "cylinder", (0, tb["cx"], (z_aro1 + z_fondo) / 2), "z",
                  (tb["r_aro"], z_aro1 - z_fondo)))
    return c


# ======================================================================================================================
# URDF y MJCF
# ======================================================================================================================

def f(v, n=5):
    return " ".join(f"{x:.{n}f}".rstrip("0").rstrip(".") if "." in f"{x:.{n}f}" else f"{x}" for x in v)


def inercia_caja(masa, lado):
    lx, ly, lz = lado
    return masa / 12 * np.array([ly ** 2 + lz ** 2, lx ** 2 + lz ** 2, lx ** 2 + ly ** 2])


def escribir_urdf(ruta, visuales, cols, cajas, juntas):
    r = ET.Element("robot", name="bongo_stand")
    ET.SubElement(ET.SubElement(r, "mujoco"), "compiler", strippath="false", discardvisual="false",
                  fusestatic="false", balanceinertia="true")
    for nombre, (rgba, *_r) in MATERIALES.items():
        ET.SubElement(ET.SubElement(r, "material", name=f"bongo_{nombre}"), "color", rgba=f(rgba, 3))
    for esl in MASAS:
        l = ET.SubElement(r, "link", name=esl)
        lo, hi = cajas[esl]
        it = ET.SubElement(l, "inertial")
        ET.SubElement(it, "origin", xyz=f((lo + hi) / 2000), rpy="0 0 0")
        ET.SubElement(it, "mass", value=f"{MASAS[esl]}")
        I = inercia_caja(MASAS[esl], (hi - lo) / 1000)
        ET.SubElement(it, "inertia", ixx=f"{I[0]:.6f}", ixy="0", ixz="0", iyy=f"{I[1]:.6f}", iyz="0", izz=f"{I[2]:.6f}")
        for archivo, material in visuales[esl]:
            v = ET.SubElement(l, "visual")
            ET.SubElement(v, "origin", xyz="0 0 0", rpy="0 0 0")
            ET.SubElement(ET.SubElement(v, "geometry"), "mesh", filename=f"mallas/{archivo}")
            ET.SubElement(v, "material", name=f"bongo_{material}")
        for e, nombre, tipo, centro, eje, medidas in cols:
            if e != esl:
                continue
            c = ET.SubElement(l, "collision", name=nombre)
            rpy = {"z": "0 0 0", "x": f"0 {np.pi / 2:.6f} 0", "y": f"{np.pi / 2:.6f} 0 0"}[eje]
            ET.SubElement(c, "origin", xyz=f(np.array(centro) / 1000), rpy=rpy)
            g = ET.SubElement(c, "geometry")
            if tipo == "cylinder":
                ET.SubElement(g, "cylinder", radius=f"{medidas[0] / 1000:.5f}", length=f"{medidas[1] / 1000:.5f}")
            elif tipo == "box":
                ET.SubElement(g, "box", size=f(np.array(medidas) / 1000))
            else:
                ET.SubElement(g, "sphere", radius=f"{medidas[0] / 1000:.5f}")
    for nombre, tipo, padre, hijo, xyz, eje, lim in juntas:
        j = ET.SubElement(r, "joint", name=nombre, type=tipo)
        ET.SubElement(j, "origin", xyz=f(np.array(xyz) / 1000), rpy="0 0 0")
        ET.SubElement(j, "parent", link=padre)
        ET.SubElement(j, "child", link=hijo)
        if eje:
            ET.SubElement(j, "axis", xyz=eje)
        if lim:
            ET.SubElement(j, "limit", lower=f"{lim[0]:.5f}", upper=f"{lim[1]:.5f}", effort="100", velocity="1")
    ET.indent(r, space="  ")
    cab = ("<?xml version=\"1.0\"?>\n<!-- GENERADO por generar_bongo.py: no editar a mano. Stand del bongo del laboratorio con su\n"
           "     bongo: juntas bongo_altura (prismatica, 0 a 0.30 m) y bongo_inclinacion (rotacional, -21 a 90 grados;\n"
           "     positivo inclina los parches hacia +x). Mallas en metros, rutas relativas a este archivo. Masas\n"
           "     ESTIMADAS. Con altura 0 e inclinacion 0, la parte superior del bongo esta a 0.977 m del suelo. -->\n")
    open(ruta, "w").write(cab + ET.tostring(r, encoding="unicode") + "\n")


def escribir_mjcf(ruta, visuales, cols, cajas, juntas, sitios, distancia):
    m = ET.Element("mujoco", model="bongo_stand")
    ET.SubElement(m, "compiler", angle="radian")
    a = ET.SubElement(m, "asset")
    for nombre, (rgba, spec, shin, refl, tex) in MATERIALES.items():
        if tex:
            ET.SubElement(a, "texture", name=f"bongo_{nombre}", type="2d", file=f"bongo/texturas/{tex}")
        attrs = dict(name=f"bongo_{nombre}", rgba=f(rgba, 3) if not tex else "1 1 1 1", specular=f"{spec}",
                     shininess=f"{shin}", reflectance=f"{refl}")
        if tex:
            attrs["texture"] = f"bongo_{nombre}"
        ET.SubElement(a, "material", **attrs)
    for esl in MASAS:
        for archivo, _ in visuales[esl]:
            ET.SubElement(a, "mesh", name=f"bongo_{archivo[:-4]}", file=f"bongo/mallas/{archivo}")
    d = ET.SubElement(m, "default")
    dv = ET.SubElement(d, "default", **{"class": "bongo_visual"})
    ET.SubElement(dv, "geom", type="mesh", contype="0", conaffinity="0", group="2", density="0")
    dc = ET.SubElement(d, "default", **{"class": "bongo_colision"})
    ET.SubElement(dc, "geom", contype="1", conaffinity="11", group="3", rgba="0.9 0.5 0.1 0.35", density="0")
    wb = ET.SubElement(m, "worldbody")
    # la base mira al robot: su +x hacia -x del mundo (giro de 180 grados sobre z)
    padre = {"bongo_base": wb}
    pos = {"bongo_base": (distancia * 1000, 0, 0)}
    quat = {"bongo_base": "0 0 0 1"}
    for nombre, tipo, p, h, xyz, eje, lim in juntas:
        pos[h], quat[h] = xyz, "1 0 0 0"
    for esl in MASAS:
        par = next((p for _, _, p, h, *_ in juntas if h == esl), None)
        b = ET.SubElement(padre[par] if par else wb, "body", name=esl, pos=f(np.array(pos[esl]) / 1000),
                          quat=quat[esl])
        padre[esl] = b
        lo, hi = cajas[esl]
        I = inercia_caja(MASAS[esl], (hi - lo) / 1000)
        ET.SubElement(b, "inertial", pos=f((lo + hi) / 2000), mass=f"{MASAS[esl]}", diaginertia=f(I, 6))
        for archivo, material in visuales[esl]:
            ET.SubElement(b, "geom", **{"class": "bongo_visual"}, mesh=f"bongo_{archivo[:-4]}",
                          material=f"bongo_{material}")
        for e, nombre, tipo, centro, eje, medidas in cols:
            if e != esl:
                continue
            q = {"z": "1 0 0 0", "x": "0.707107 0 0.707107 0", "y": "0.707107 -0.707107 0 0"}[eje]
            size = ((medidas[0], medidas[1] / 2) if tipo == "cylinder" else
                    tuple(np.array(medidas) / 2) if tipo == "box" else medidas)
            ET.SubElement(b, "geom", **{"class": "bongo_colision"}, name=nombre, type=tipo,
                          pos=f(np.array(centro) / 1000), quat=q, size=f(np.array(size) / 1000))
        for e, nombre, p in sitios:
            if e == esl:
                ET.SubElement(b, "site", name=nombre, pos=f(np.array(p) / 1000), size="0.012", rgba="0 0.8 0 0.7",
                              group="4")
    ET.indent(m, space="  ")
    cab = ("<!-- GENERADO por bongo/generar_bongo.py: no editar a mano. El stand con el bongo, para incluir en escena.xml.\n"
           "     Sin juntas: la altura (pos de bongo_link2) y la inclinacion (quat de bongo_link3) se fijan al cargar\n"
           "     (modelo/escena.py, con MjSpec). Aqui, altura 0 e inclinacion 0. Colisiones: contype 1, conaffinity 11\n"
           "     (chocan con los brazos del robot). Sitios: centro de cada parche, con z normal al parche. -->\n")
    open(ruta, "w").write(cab + ET.tostring(m, encoding="unicode") + "\n")


# ======================================================================================================================

def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--origen", default=ORIGEN, help="carpeta con los modelos de Autodesk (por defecto %(default)s)")
    ap.add_argument("--distancia", type=float, default=0.30,
                    help="x del eje del stand en la escena, m (lo que pone bongo_stand.xml por defecto)")
    a = ap.parse_args()
    t0 = time.time()
    os.makedirs(DIR_MALLAS, exist_ok=True)
    texturas()

    piezas_s, info_s = stand(a.origen)
    cromo3, negro3, info_l3 = link3_nuevo(info_s)
    piezas_s.setdefault(("bongo_link3", "cromo"), []).extend(cromo3)
    piezas_s.setdefault(("bongo_link3", "goma"), []).extend(negro3)
    piezas_b, info_b = bongo(a.origen)

    # posicion del bongo en el link3: la union contra el brazo de +x de la U, apoyada en su base
    xyz_bongo = (info_l3["union_x"], info_s["acople_y"], EJE_A_U)
    juntas = [("bongo_altura", "prismatic", "bongo_base", "bongo_link2", (0, 0, info_s["z_eje0"]), "0 0 1",
               (CARRERA[0], CARRERA[1])),
              ("bongo_inclinacion", "revolute", "bongo_link2", "bongo_link3", (0, 0, 0), "0 1 0",
               tuple(np.radians(INCLINACION))),
              ("bongo_fijo", "fixed", "bongo_link3", "bongo", xyz_bongo, None, None)]

    # mallas: una por eslabon y material
    visuales, cajas, resumen = {e: [] for e in MASAS}, {}, []
    cab = "Generado por g1_play/g1_bongo/modelo/bongo/generar_bongo.py (metros)"
    lineas_mtl = [f"# {cab}"]
    for nombre, (rgba, _s, _h, _r, tex) in MATERIALES.items():
        lineas_mtl += [f"newmtl bongo_{nombre}", f"Kd {f(rgba[:3], 3)}", "Ka 0 0 0", "Ks 0.3 0.3 0.3", "Ns 50", "d 1"]
        if tex:
            lineas_mtl.append(f"map_Kd ../texturas/{tex}")
    open(os.path.join(DIR_MALLAS, "bongo.mtl"), "w").write("\n".join(lineas_mtl) + "\n")
    todos = {e: [] for e in MASAS}
    for (esl, mat), lista in sorted(piezas_s.items()):
        red = [M.decimar(V, F, max_caras(V)) for V, F in lista]
        V, F = M.unir(red)
        archivo = f"{esl.replace('bongo_', 'stand_')}_{mat}.obj"
        M.escribir_obj(os.path.join(DIR_MALLAS, archivo), V, F, mtllib="bongo.mtl", material=f"bongo_{mat}",
                       cabecera=cab)
        visuales[esl].append((archivo, mat))
        todos[esl].append(V)
        resumen.append((archivo, len(F)))
    for mat, lista in sorted(piezas_b.items()):
        V, F = M.unir([(V, F) for V, F, _ in lista])
        uv = None if lista[0][2] is None else np.vstack([u for _, _, u in lista])
        archivo = f"bongo_{mat}.obj"
        M.escribir_obj(os.path.join(DIR_MALLAS, archivo), V, F, uv=uv, mtllib="bongo.mtl", material=f"bongo_{mat}",
                       cabecera=cab)
        visuales["bongo"].append((archivo, mat))
        todos["bongo"].append(V)
        resumen.append((archivo, len(F)))
    for e in MASAS:
        P = np.vstack(todos[e])
        cajas[e] = (P.min(0), P.max(0))

    cols = colisiones(info_s, info_l3, info_b)
    sitios = [("bongo", f"centro_parche_{lado}", t["centro"]) for lado, t in info_b["tambores"].items()]
    escribir_urdf(os.path.join(AQUI, "bongo_stand.urdf"), visuales, cols, cajas, juntas)
    escribir_mjcf(MJCF, visuales, cols, cajas, juntas, sitios, a.distancia)

    print(f"generar_bongo: {time.time() - t0:.0f} s")
    print(f"  base: estirada por tramos {info_s['base_tramos'][0]} -> {info_s['base_tramos'][1]} mm")
    print(f"  eje de giro a {info_s['z_eje0']:.0f} mm del suelo con la altura en 0")
    print(f"  link3: acople girado {info_s['giro_acople']:+.1f} grados a la vertical y de x = "
          f"{info_s['acople_x_modelo']:.1f} a {-EJE_A_TUBO3:.1f} mm (y = {info_s['acople_y']:.1f}); "
          f"union en x = {info_l3['union_x']:.1f} mm")
    print(f"  union: ancho x {info_b['k_ancho']:.4f}")
    for lado, t in info_b["tambores"].items():
        print(f"  tambor {lado}: centro y = {t['cx']:.1f} mm, parche r = {t['r_parche']:.1f}, aro r = {t['r_aro']:.1f}; "
              f"estirado x {t['estira']:.3f}; alto del modelo {t['altura_modelo']:.1f} mm")
    total = 0
    for archivo, n in resumen:
        kb = os.path.getsize(os.path.join(DIR_MALLAS, archivo)) / 1024
        total += kb
        print(f"  mallas/{archivo}: {n} triangulos, {kb:.0f} kB")
    print(f"  mallas: {total / 1024:.1f} MB")


if __name__ == "__main__":
    main()
