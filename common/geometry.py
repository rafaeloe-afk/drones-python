import heapq
import math

EPS = 1e-9

def orientation(p, q, r):
    val = (q[1] - p[1]) * (r[0] - q[0]) - (q[0] - p[0]) * (r[1] - q[1])
    if abs(val) < EPS:
        return 0  # colineal
    return 1 if val > 0 else 2  # 1: horario, 2: antihorario

def on_segment(p, q, r):
    return (min(p[0], r[0]) - EPS <= q[0] <= max(p[0], r[0]) + EPS and
            min(p[1], r[1]) - EPS <= q[1] <= max(p[1], r[1]) + EPS)

def segments_intersect(p1, q1, p2, q2):
    """Test exacto de intersección entre segmentos p1q1 y p2q2."""
    o1 = orientation(p1, q1, p2)
    o2 = orientation(p1, q1, q2)
    o3 = orientation(p2, q2, p1)
    o4 = orientation(p2, q2, q1)

    if o1 != o2 and o3 != o4:
        return True
    if o1 == 0 and on_segment(p1, p2, q1):
        return True
    if o2 == 0 and on_segment(p1, q2, q1):
        return True
    if o3 == 0 and on_segment(p2, p1, q2):
        return True
    if o4 == 0 and on_segment(p2, q1, q2):
        return True
    return False

def point_in_polygon(pt, poly):
    x, y = pt
    inside = False
    n = len(poly)
    for i in range(n):
        p1 = poly[i]
        p2 = poly[(i + 1) % n]
        if ((p1[1] > y) != (p2[1] > y)) and (x < (p2[0] - p1[0]) * (y - p1[1]) / (p2[1] - p1[1] + 1e-15) + p1[0]):
            inside = not inside
    return inside

def segment_hits_polygons(p1, p2, polygons):
    """Comprueba si el segmento p1-p2 cruza algún polígono no-fly."""
    mid = ((p1[0] + p2[0]) / 2.0, (p1[1] + p2[1]) / 2.0)
    for poly in polygons:
        if point_in_polygon(mid, poly):
            return True
        m = len(poly)
        for i in range(m):
            e1 = tuple(poly[i])
            e2 = tuple(poly[(i + 1) % m])
            # Permitir tocar exactamente un vértice compartido
            if p1 in (e1, e2) or p2 in (e1, e2):
                continue
            if segments_intersect(p1, p2, e1, e2):
                return True
    return False

def edge_weights(p1, p2, risk_center, battery_rate):
    """Devuelve vector (distancia, riesgo, consumo_bateria) para un tramo libre."""
    dist = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
    mid_x = (p1[0] + p2[0]) / 2.0
    mid_y = (p1[1] + p2[1]) / 2.0
    d_risk = math.hypot(mid_x - risk_center[0], mid_y - risk_center[1])
    # Riesgo mayor cerca del centro sensible
    risk_factor = 1.0 + 4.0 * math.exp(-(d_risk ** 2) / (2 * 25.0 ** 2))
    risk = dist * risk_factor
    batt = dist * battery_rate
    return (dist, risk, batt)

def build_visibility_matrix(instance):
    """
    Construye el grafo de visibilidad (nodos + vértices de polígonos) y calcula
    las rutas factibles más cortas entre todos los nodos operativos (hub, chargers, targets).
    """
    op_nodes = [instance["hub"]] + instance["chargers"] + instance["targets"]
    op_nodes.sort(key=lambda n: n["id"])
    
    # Vértices auxiliares ligeramente desplazados hacia fuera de los polígonos para rodearlos
    poly_vertices = []
    for poly in instance["no_fly_zones"]:
        cx = sum(p[0] for p in poly) / len(poly)
        cy = sum(p[1] for p in poly) / len(poly)
        for vx, vy in poly:
            dx, dy = vx - cx, vy - cy
            norm = math.hypot(dx, dy) or 1.0
            poly_vertices.append((vx + 0.5 * dx / norm, vy + 0.5 * dy / norm))

    all_pts = [(n["x"], n["y"]) for n in op_nodes] + poly_vertices
    total_pts = len(all_pts)
    adj = {i: [] for i in range(total_pts)}

    for i in range(total_pts):
        for j in range(i + 1, total_pts):
            if not segment_hits_polygons(all_pts[i], all_pts[j], instance["no_fly_zones"]):
                w = edge_weights(all_pts[i], all_pts[j], instance["risk_zone_center"], instance["battery_rate"])
                adj[i].append((j, w))
                adj[j].append((i, w))

    # Dijkstra desde cada nodo operativo para obtener matriz de costes vectoriales y caminos
    n_op = len(op_nodes)
    dist_matrix = {}
    path_matrix = {}

    for src in range(n_op):
        pq = [(0.0, src)]
        best_cost = {src: (0.0, 0.0, 0.0)}
        parent = {src: None}
        while pq:
            d_curr, u = heapq.heappop(pq)
            if d_curr > best_cost[u][0] + EPS:
                continue
            for v, (w_d, w_r, w_b) in adj[u]:
                nd = best_cost[u][0] + w_d
                if v not in best_cost or nd < best_cost[v][0] - EPS:
                    best_cost[v] = (nd, best_cost[u][1] + w_r, best_cost[u][2] + w_b)
                    parent[v] = u
                    heapq.heappush(pq, (nd, v))

        for dst in range(n_op):
            if dst in best_cost:
                dist_matrix[(src, dst)] = best_cost[dst]
                # Reconstruir coordenadas del camino
                coords = []
                curr = dst
                while curr is not None:
                    coords.append(all_pts[curr])
                    curr = parent[curr]
                path_matrix[(src, dst)] = list(reversed(coords))

    return op_nodes, dist_matrix, path_matrix