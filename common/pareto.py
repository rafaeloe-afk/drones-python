import math

def dominates(obj_a, obj_b):
    """True si obj_a domina a obj_b (minimización en los 3 objetivos)."""
    not_worse = all(a <= b for a, b in zip(obj_a, obj_b))
    strictly_better = any(a < b for a, b in zip(obj_a, obj_b))
    return not_worse and strictly_better

def filter_pareto(solutions):
    """
    solutions: lista de dicts con clave 'objectives': (dist, risk, recharges)
    Devuelve subconjunto no dominado ordenado por distancia.
    """
    pareto = []
    for cand in solutions:
        c_obj = cand["objectives"]
        if any(dominates(other["objectives"], c_obj) for other in solutions if other is not cand):
            continue
        # Evitar duplicados exactos
        if not any(all(abs(a - b) < 1e-6 for a, b in zip(p["objectives"], c_obj)) for p in pareto):
            pareto.append(cand)
    pareto.sort(key=lambda s: s["objectives"])
    return pareto

def hypervolume_2d(points, ref_x, ref_y):
    """Hipervolumen 2D exacto (minimización) dado punto de referencia (ref_x, ref_y)."""
    valid = [(x, y) for x, y in points if x < ref_x and y < ref_y]
    if not valid:
        return 0.0
    valid.sort(key=lambda p: p[0])
    hv = 0.0
    curr_y = ref_y
    for x, y in valid:
        if y < curr_y:
            hv += (ref_x - x) * (curr_y - y)
            curr_y = y
    return hv

def compute_hypervolume_3d(pareto_front, nadir):
    """
    Hipervolumen 3D exacto aprovechando que el 3er objetivo (recargas) es entero.
    nadir = (max_dist, max_risk, max_recharges)
    """
    if not pareto_front:
        return 0.0
    ref_d, ref_r, ref_k = nadir
    objs = [s["objectives"] for s in pareto_front if s["objectives"][2] < ref_k]
    if not objs:
        return 0.0

    # Normalizar a [0, 1] respecto al punto nadir
    norm_objs = [(d / ref_d, r / ref_r, int(k)) for d, r, k in objs]
    max_k_int = int(math.ceil(ref_k))
    hv_total = 0.0

    for k_slice in range(max_k_int):
        # Puntos con recargas <= k_slice dominan la capa [k_slice, k_slice + 1]
        pts_2d = [(d, r) for d, r, k in norm_objs if k <= k_slice]
        area_2d = hypervolume_2d(pts_2d, 1.0, 1.0)
        hv_total += area_2d * (1.0 / ref_k)

    return hv_total

def compute_diversity(pareto_front, nadir):
    """Distancia euclidiana media entre soluciones consecutivas en espacio normalizado."""
    if len(pareto_front) < 2:
        return 0.0
    ref_d, ref_r, ref_k = nadir
    pts = sorted(
        [(s["objectives"][0] / ref_d, s["objectives"][1] / ref_r, s["objectives"][2] / ref_k) for s in pareto_front]
    )
    dists = [
        math.sqrt(sum((a - b) ** 2 for a, b in zip(pts[i], pts[i + 1])))
        for i in range(len(pts) - 1)
    ]
    return sum(dists) / len(dists)