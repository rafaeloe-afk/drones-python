import time
from common.evaluator import evaluate_tour
from common.pareto import dominates, filter_pareto
from geo_heuristic.solver import solve_geo_heuristic

def _mst_lower_bound(unvisited, curr_node, hub_id, dist_matrix, obj_idx):
    """
    Cota inferior admisible (MST de Prim + 2 aristas de conexión)
    para el objetivo obj_idx (0: distancia, 1: riesgo).
    """
    if not unvisited:
        return dist_matrix[(curr_node, hub_id)][obj_idx] if (curr_node, hub_id) in dist_matrix else 0.0

    nodes = list(unvisited)
    # Conexión mínima desde curr_node y hacia hub_id
    min_from_curr = min((dist_matrix[(curr_node, u)][obj_idx] for u in nodes if (curr_node, u) in dist_matrix), default=0.0)
    min_to_hub = min((dist_matrix[(u, hub_id)][obj_idx] for u in nodes if (u, hub_id) in dist_matrix), default=0.0)

    if len(nodes) == 1:
        return min_from_curr + min_to_hub

    # Prim sobre unvisited
    in_tree = {nodes[0]}
    mst_cost = 0.0
    while len(in_tree) < len(nodes):
        best_w = float("inf")
        best_v = None
        for u in in_tree:
            for v in nodes:
                if v not in in_tree and (u, v) in dist_matrix:
                    w = dist_matrix[(u, v)][obj_idx]
                    if w < best_w:
                        best_w = w
                        best_v = v
        if best_v is None:
            break
        in_tree.add(best_v)
        mst_cost += best_w

    return min_from_curr + mst_cost + min_to_hub

def solve_exact_bb(instance, dist_matrix, time_limit=15.0):
    """
    Branch-and-Bound Multiobjetivo con cota superior inicial heurística,
    poda por cotas inferiores MST y límite de tiempo para instancias grandes.
    """
    start_time = time.perf_counter()
    hub_id = instance["hub"]["id"]
    charger_ids = [c["id"] for c in instance["chargers"]]
    target_ids = [t["id"] for t in instance["targets"]]
    max_batt = instance["battery_capacity"]
    n_targets = len(target_ids)

    # Cota superior inicial (warm start) para podar agresivamente desde el inicio
    pareto_archive = solve_geo_heuristic(instance, dist_matrix)
    timed_out = False

    # Precalcular reserva mínima de batería desde cada target a su cargador más cercano
    min_reserve = {}
    for t in target_ids:
        min_reserve[t] = min((dist_matrix[(t, c)][2] for c in charger_ids if (t, c) in dist_matrix), default=0.0)

    def backtrack(curr, visited_set, dist_acc, risk_acc, batt, recharges, order_acc):
        nonlocal pareto_archive, timed_out
        if time.perf_counter() - start_time > time_limit:
            timed_out = True
            return

        unvisited = [t for t in target_ids if t not in visited_set]

        # Poda por cotas inferiores (Lower Bounds)
        lb_d = dist_acc + _mst_lower_bound(unvisited, curr, hub_id, dist_matrix, 0)
        lb_r = risk_acc + _mst_lower_bound(unvisited, curr, hub_id, dist_matrix, 1)
        lb_vec = (lb_d, lb_r, recharges)

        if any(dominates(sol["objectives"], lb_vec) for sol in pareto_archive):
            return

        # Caso base: todos los destinos visitados -> volver al hub
        if len(visited_set) == n_targets:
            res = evaluate_tour(order_acc, instance, dist_matrix)
            if res is not None:
                obj = (res[0], res[1], res[2])
                if not any(dominates(sol["objectives"], obj) for sol in pareto_archive):
                    pareto_archive.append({
                        "objectives": obj,
                        "target_order": list(order_acc),
                        "full_sequence": res[3]
                    })
                    pareto_archive = filter_pareto(pareto_archive)
            return

        # Ordenar ramas prometedoras (vecino más cercano primero)
        unvisited.sort(key=lambda nxt: dist_matrix[(curr, nxt)][0] if (curr, nxt) in dist_matrix else float("inf"))

        for nxt in unvisited:
            if timed_out:
                return
            if (curr, nxt) not in dist_matrix:
                continue

            d_step, r_step, b_step = dist_matrix[(curr, nxt)]
            req_batt = b_step + min_reserve[nxt]

            if batt >= req_batt:
                visited_set.add(nxt)
                order_acc.append(nxt)
                backtrack(nxt, visited_set, dist_acc + d_step, risk_acc + r_step, batt - b_step, recharges, order_acc)
                order_acc.pop()
                visited_set.remove(nxt)
            else:
                # Probar desviarse a una estación de recarga alcanzable
                for c in charger_ids:
                    if (curr, c) in dist_matrix and (c, nxt) in dist_matrix:
                        dc, rc, bc = dist_matrix[(curr, c)]
                        dn, rn, bn = dist_matrix[(c, nxt)]
                        if batt >= bc and max_batt >= bn + min_reserve[nxt]:
                            visited_set.add(nxt)
                            order_acc.append(nxt)
                            backtrack(
                                nxt, visited_set,
                                dist_acc + dc + dn,
                                risk_acc + rc + rn,
                                max_batt - bn,
                                recharges + 1,
                                order_acc
                            )
                            order_acc.pop()
                            visited_set.remove(nxt)

    backtrack(hub_id, set(), 0.0, 0.0, max_batt, 0, [])
    return filter_pareto(pareto_archive), timed_out