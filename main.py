import argparse
import json
import time
import tracemalloc
from common.geometry import build_visibility_matrix
from exact_bb.solver import solve_exact_bb
from geo_heuristic.solver import solve_geo_heuristic
from metaheuristic.solver import solve_metaheuristic

def main():
    parser = argparse.ArgumentParser(description="Optimización Multiobjetivo de Rutas de Drones")
    parser.add_argument("--instance", type=str, default="data/inst_10.json", help="Ruta al archivo .json")
    parser.add_argument("--algo", type=str, choices=["all", "bb", "geo", "meta"], default="all")
    parser.add_argument("--bb-timeout", type=float, default=15.0, help="Tiempo límite para Branch-and-Bound (s)")
    args = parser.parse_args()

    with open(args.instance, "r", encoding="utf-8") as f:
        instance = json.load(f)

    print(f"=== Instancia: {instance['name']} (N={len(instance['targets'])}, Zonas No-Fly={len(instance['no_fly_zones'])}) ===")
    _, dist_matrix, _ = build_visibility_matrix(instance)

    algos = ["geo", "meta", "bb"] if args.algo == "all" else [args.algo]

    for algo in algos:
        tracemalloc.start()
        t0 = time.perf_counter()
        timed_out = False

        if algo == "geo":
            front = solve_geo_heuristic(instance, dist_matrix)
            name = "Heurística Geométrica"
        elif algo == "meta":
            front = solve_metaheuristic(instance, dist_matrix)
            name = "Metaheurística (MOSA)"
        else:
            front, timed_out = solve_exact_bb(instance, dist_matrix, time_limit=args.bb_timeout)
            name = "Branch-and-Bound Exacto"

        elapsed = time.perf_counter() - t0
        _, peak_mem = tracemalloc.get_traced_memory()
        tracemalloc.stop()

        status = " [TIMEOUT - Mejor cota]" if timed_out else ""
        print(f"\n--- {name}{status} ---")
        print(f"Tiempo: {elapsed:.4f} s | Memoria pico: {peak_mem / 1024:.2f} KB | Soluciones Pareto: {len(front)}")
        for i, sol in enumerate(front[:5]):
            d, r, k = sol["objectives"]
            print(f"  Sol {i+1}: Distancia={d:.2f}, Riesgo={r:.2f}, Recargas={k}")

if __name__ == "__main__":
    main()