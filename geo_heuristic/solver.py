from common.evaluator import evaluate_tour
from common.pareto import filter_pareto

def solve_geo_heuristic(instance, dist_matrix):
    """
    Construye rutas mediante Inserción Más Barata (Cheapest Insertion)
    variando el peso alpha entre distancia (alpha) y riesgo (1 - alpha)
    para aproximar el Frente de Pareto de forma ultrarrápida.
    """
    target_ids = [t["id"] for t in instance["targets"]]
    if not target_ids:
        return []

    # Normalizadores aproximados
    max_d = max((v[0] for v in dist_matrix.values()), default=1.0) or 1.0
    max_r = max((v[1] for v in dist_matrix.values()), default=1.0) or 1.0

    candidates = []
    alphas = [0.0, 0.15, 0.3, 0.5, 0.7, 0.85, 1.0]

    for alpha in alphas:
        def edge_cost(u, v):
            d, r, _ = dist_matrix[(u, v)]
            return alpha * (d / max_d) + (1.0 - alpha) * (r / max_r)

        # Empezar con el destino más cercano (ponderado) al hub
        hub = instance["hub"]["id"]
        first = min(target_ids, key=lambda t: edge_cost(hub, t))
        tour = [first]
        unvisited = set(target_ids) - {first}

        while unvisited:
            best_t = None
            best_pos = 0
            best_inc = float("inf")

            for t in unvisited:
                for pos in range(len(tour) + 1):
                    prev_node = hub if pos == 0 else tour[pos - 1]
                    next_node = hub if pos == len(tour) else tour[pos]
                    if (prev_node, t) not in dist_matrix or (t, next_node) not in dist_matrix:
                        continue
                    inc = edge_cost(prev_node, t) + edge_cost(t, next_node) - edge_cost(prev_node, next_node)
                    if inc < best_inc:
                        best_inc = inc
                        best_t = t
                        best_pos = pos

            if best_t is None:
                break
            tour.insert(best_pos, best_t)
            unvisited.remove(best_t)

        res = evaluate_tour(tour, instance, dist_matrix)
        if res is not None:
            d, r, k, seq = res
            candidates.append({
                "objectives": (d, r, k),
                "target_order": tour,
                "full_sequence": seq
            })

    return filter_pareto(candidates)