import math
import random
from common.evaluator import evaluate_tour
from common.pareto import dominates, filter_pareto
from geo_heuristic.solver import solve_geo_heuristic

def solve_metaheuristic(instance, dist_matrix, seed=42, max_iter=1500):
    """
    Simulated Annealing Multiobjetivo (MOSA) con operadores 2-opt, Swap e Insert,
    escalarización aleatoria de pesos y archivo externo de Pareto.
    """
    rng = random.Random(seed)
    target_ids = [t["id"] for t in instance["targets"]]
    n = len(target_ids)
    if n == 0:
        return []

    # Inicializar desde soluciones geométricas si existen, o permutación aleatoria
    archive = solve_geo_heuristic(instance, dist_matrix)
    if archive:
        curr_order = list(archive[0]["target_order"])
        curr_obj = archive[0]["objectives"]
    else:
        curr_order = list(target_ids)
        rng.shuffle(curr_order)
        res = evaluate_tour(curr_order, instance, dist_matrix)
        while res is None:
            rng.shuffle(curr_order)
            res = evaluate_tour(curr_order, instance, dist_matrix)
        curr_obj = (res[0], res[1], res[2])
        archive.append({"objectives": curr_obj, "target_order": list(curr_order), "full_sequence": res[3]})

    # Factores de escala para equilibrar energía
    scale_d = max(curr_obj[0], 1.0)
    scale_r = max(curr_obj[1], 1.0)

    T = 0.25
    cooling = 0.996

    for it in range(max_iter):
        # Cambiar vector de preferencias periódicamente para explorar todo el frente
        if it % 50 == 0:
            w_d = rng.uniform(0.1, 0.9)
            w_r = 1.0 - w_d
            w_k = 0.35

        cand_order = list(curr_order)
        op = rng.choice(["2opt", "swap", "insert"])

        if n >= 2:
            i, j = sorted(rng.sample(range(n), 2))
            if op == "2opt":
                cand_order[i:j + 1] = reversed(cand_order[i:j + 1])
            elif op == "swap":
                cand_order[i], cand_order[j] = cand_order[j], cand_order[i]
            else:
                node = cand_order.pop(j)
                cand_order.insert(i, node)

        res = evaluate_tour(cand_order, instance, dist_matrix)
        if res is None:
            T *= cooling
            continue

        cand_obj = (res[0], res[1], res[2])

        # Criterio de aceptación multiobjetivo
        accept = False
        if dominates(cand_obj, curr_obj):
            accept = True
        else:
            e_curr = w_d * (curr_obj[0] / scale_d) + w_r * (curr_obj[1] / scale_r) + w_k * curr_obj[2]
            e_cand = w_d * (cand_obj[0] / scale_d) + w_r * (cand_obj[1] / scale_r) + w_k * cand_obj[2]
            delta = e_cand - e_curr
            if delta <= 0 or rng.random() < math.exp(-delta / max(T, 1e-6)):
                accept = True

        if accept:
            curr_order = cand_order
            curr_obj = cand_obj
            # Añadir al archivo si no está dominado por el archivo actual
            if not any(dominates(sol["objectives"], cand_obj) for sol in archive):
                archive.append({
                    "objectives": cand_obj,
                    "target_order": list(cand_order),
                    "full_sequence": res[3]
                })
                if len(archive) > 80:
                    archive = filter_pareto(archive)

        T *= cooling

    return filter_pareto(archive)