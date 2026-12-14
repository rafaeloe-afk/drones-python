import csv
import json
import os
import time
import tracemalloc
import matplotlib.pyplot as plt
import numpy as np

from common.geometry import build_visibility_matrix
from common.pareto import compute_diversity, compute_hypervolume_3d
from exact_bb.solver import solve_exact_bb
from geo_heuristic.solver import solve_geo_heuristic
from metaheuristic.solver import solve_metaheuristic

def plot_sample_route(instance, path_matrix, solution, filename):
    fig, ax = plt.subplots(figsize=(7, 7))
    # Polígonos no-fly
    for idx, poly in enumerate(instance["no_fly_zones"]):
        xs = [p[0] for p in poly] + [poly[0][0]]
        ys = [p[1] for p in poly] + [poly[0][1]]
        ax.fill(xs, ys, color="red", alpha=0.3, label="Zona No-Fly" if idx == 0 else "")
        ax.plot(xs, ys, color="darkred", linewidth=1.5)

    # Ruta completa rodeando obstáculos
    seq = solution["full_sequence"]
    for i in range(len(seq) - 1):
        pts = path_matrix[(seq[i], seq[i + 1])]
        px = [p[0] for p in pts]
        py = [p[1] for p in pts]
        ax.plot(px, py, color="royalblue", linewidth=1.8, zorder=3)

    # Nodos
    hub = instance["hub"]
    ax.scatter([hub["x"]], [hub["y"]], c="black", s=120, marker="s", label="Hub Central", zorder=5)
    cx = [c["x"] for c in instance["chargers"]]
    cy = [c["y"] for c in instance["chargers"]]
    ax.scatter(cx, cy, c="green", s=100, marker="^", label="Estación Recarga", zorder=5)
    tx = [t["x"] for t in instance["targets"]]
    ty = [t["y"] for t in instance["targets"]]
    ax.scatter(tx, ty, c="orange", s=60, edgecolors="black", label="Destino", zorder=4)

    d, r, k = solution["objectives"]
    ax.set_title(f"Ruta Factible ({instance['name']}) - Dist: {d:.1f}, Riesgo: {r:.1f}, Recargas: {k}")
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 100)
    ax.grid(True, linestyle="--", alpha=0.4)
    ax.legend(loc="upper right")
    plt.tight_layout()
    plt.savefig(filename, dpi=200)
    plt.close()

def run_all():
    os.makedirs("results", exist_ok=True)
    ns = [10, 15, 20, 25]
    replicates = 5
    algos = ["geo", "meta", "bb"]
    algo_labels = {"geo": "Heurística Geométrica", "meta": "Metaheurística (MOSA)", "bb": "Branch-and-Bound"}

    records = []

    for n in ns:
        with open(f"data/inst_{n}.json", "r", encoding="utf-8") as f:
            instance = json.load(f)

        _, dist_matrix, path_matrix = build_visibility_matrix(instance)
        print(f"\nEjecutando benchmarks para N={n} ({replicates} réplicas)...")

        # Guardar todos los frentes para calcular un punto Nadir común por instancia
        all_fronts = {a: [] for a in algos}
        times = {a: [] for a in algos}
        mems = {a: [] for a in algos}

        for rep in range(replicates):
            for a in algos:
                tracemalloc.start()
                t0 = time.perf_counter()

                if a == "geo":
                    front = solve_geo_heuristic(instance, dist_matrix)
                elif a == "meta":
                    front = solve_metaheuristic(instance, dist_matrix, seed=100 + rep)
                else:
                    # Timeout de 10s por réplica para que N=20 y N=25 no bloqueen
                    front, _ = solve_exact_bb(instance, dist_matrix, time_limit=10.0)

                dt = time.perf_counter() - t0
                _, peak = tracemalloc.get_traced_memory()
                tracemalloc.stop()

                times[a].append(dt)
                mems[a].append(peak / 1024.0)  # KB
                all_fronts[a].append(front)

        # Punto de referencia Nadir común para N
        all_objs = [s["objectives"] for a in algos for f_rep in all_fronts[a] for s in f_rep]
        nadir = (
            max(o[0] for o in all_objs) * 1.1,
            max(o[1] for o in all_objs) * 1.1,
            max(o[2] for o in all_objs) + 1.0
        )

        # Guardar visualización de ruta de ejemplo para N=15
        if n == 15 and all_fronts["meta"][0]:
            plot_sample_route(instance, path_matrix, all_fronts["meta"][0][0], "results/mapa_ruta_N15.png")

        for a in algos:
            hvs = [compute_hypervolume_3d(f_rep, nadir) for f_rep in all_fronts[a]]
            divs = [compute_diversity(f_rep, nadir) for f_rep in all_fronts[a]]
            rec = {
                "N": n,
                "algorithm": a,
                "label": algo_labels[a],
                "time_mean_s": np.mean(times[a]),
                "time_std_s": np.std(times[a]),
                "mem_peak_kb": np.max(mems[a]),
                "hv_mean": np.mean(hvs),
                "hv_std": np.std(hvs),
                "div_mean": np.mean(divs),
                "pareto_size": np.mean([len(f_rep) for f_rep in all_fronts[a]])
            }
            records.append(rec)
            print(f"  {algo_labels[a]:22s} | T={rec['time_mean_s']:.4f}s | RAM={rec['mem_peak_kb']:.1f}KB | HV={rec['hv_mean']:.4f} | Div={rec['div_mean']:.4f}")

    # Exportar CSV
    with open("results/metrics.csv", "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=records[0].keys())
        writer.writeheader()
        writer.writerows(records)

    # --- GENERACIÓN DE LAS 3 GRÁFICAS PEDIDAS ---
    colors = {"geo": "#2ca02c", "meta": "#1f77b4", "bb": "#d62728"}
    markers = {"geo": "o", "meta": "s", "bb": "^"}

    # 1. Tiempo vs N (escala logarítmica)
    plt.figure(figsize=(8, 5))
    for a in algos:
        sub = [r for r in records if r["algorithm"] == a]
        plt.errorbar(
            [r["N"] for r in sub], [r["time_mean_s"] for r in sub],
            yerr=[r["time_std_s"] for r in sub],
            label=algo_labels[a], color=colors[a], marker=markers[a], linewidth=2, capsize=4
        )
    plt.yscale("log")
    plt.xticks(ns)
    plt.xlabel("Número de destinos (N)")
    plt.ylabel("Tiempo medio de ejecución [s] (escala log)")
    plt.title("Escalabilidad Temporal por Enfoque (5 réplicas)")
    plt.grid(True, which="both", linestyle="--", alpha=0.5)
    plt.legend()
    plt.tight_layout()
    plt.savefig("results/1_tiempo_vs_N.png", dpi=200)
    plt.close()

    # 2. Hipervolumen dominado
    plt.figure(figsize=(8, 5))
    x = np.arange(len(ns))
    width = 0.25
    for idx, a in enumerate(algos):
        sub = [r for r in records if r["algorithm"] == a]
        plt.bar(
            x + (idx - 1) * width, [r["hv_mean"] for r in sub],
            yerr=[r["hv_std"] for r in sub], width=width,
            label=algo_labels[a], color=colors[a], capsize=3
        )
    plt.xticks(x, [f"N={n}" for n in ns])
    plt.xlabel("Tamaño de instancia")
    plt.ylabel("Hipervolumen Normalizado (mayor es mejor)")
    plt.title("Calidad del Frente de Pareto: Hipervolumen Dominado")
    plt.grid(axis="y", linestyle="--", alpha=0.5)
    plt.legend()
    plt.tight_layout()
    plt.savefig("results/2_hipervolumen.png", dpi=200)
    plt.close()

    # 3. Diversidad de la frontera
    plt.figure(figsize=(8, 5))
    for a in algos:
        sub = [r for r in records if r["algorithm"] == a]
        plt.plot(
            [r["N"] for r in sub], [r["div_mean"] for r in sub],
            label=algo_labels[a], color=colors[a], marker=markers[a], linewidth=2
        )
    plt.xticks(ns)
    plt.xlabel("Número de destinos (N)")
    plt.ylabel("Distancia media entre soluciones consecutivas")
    plt.title("Diversidad de la Frontera de Pareto Aproximada")
    plt.grid(True, linestyle="--", alpha=0.5)
    plt.legend()
    plt.tight_layout()
    plt.savefig("results/3_diversidad_pareto.png", dpi=200)
    plt.close()

    print("\n¡Listo! Revisa results/metrics.csv y las gráficas PNG en results/.")

if __name__ == "__main__":
    run_all()