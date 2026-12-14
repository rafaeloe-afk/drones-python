# Optimización Multiobjetivo de Rutas de Distribución con Drones

Este proyecto implementa y compara tres enfoques algorítmicos para resolver el problema de planificación de rutas de distribución con drones sobre grafos dirigidos ponderados, considerando simultáneamente tres objetivos en conflicto (distancia total, riesgo acumulado sobre zonas sensibles y número de paradas de recarga), restricciones de autonomía de batería y evasión geométrica de zonas prohibidas (no-fly).

---

## Estructura del Proyecto


```text
Actividad-2/
├── Makefile                        # Automatización de tareas (setup, ejecución, experimentos)
├── main.py                         # Punto de entrada CLI para ejecutar sobre una instancia .json
├── README.md                       # Documentación del proyecto
├── common/
│   ├── \_\_init\_\_.py
│   ├── geometry.py                 # Test de intersección de segmentos y Grafo de Visibilidad (Dijkstra)
│   ├── evaluator.py                # Simulación de ruta, consumo energético e inserción de recargas
│   └── pareto.py                   # Dominancia de Pareto, Hipervolumen 3D y Diversidad
├── exact\_bb/
│   ├── \_\_init\_\_.py
│   └── solver.py                   # Branch-and-Bound multiobjetivo con cotas inferiores MST y timeout
├── geo\_heuristic/
│   ├── \_\_init\_\_.py
│   └── solver.py                   # Heurística geométrica (Cheapest Insertion con barrido de pesos)
├── metaheuristic/
│   ├── \_\_init\_\_.py
│   └── solver.py                   # Simulated Annealing Multiobjetivo (MOSA)
├── experiments/
│   ├── generate\_instances.py       # Generador de instancias .json (N = 10, 15, 20, 25)
│   └── run\_experiments.py          # Evaluación experimental (5 réplicas) y generación de gráficas
├── data/                           # Instancias de prueba en formato JSON
└── results/                        # Métricas CSV y gráficas generadas en PNG
```
## Instrucciones de Ejecución

Abre una terminal dentro de la carpeta raíz del proyecto (`Actividad-2/`) y sigue estos pasos:

### Opción A: Ejecución directa con Python (Windows / Linux / macOS)

**1. Instalar dependencias:**

```bash
pip install numpy matplotlib

```

**2. Generar las instancias de prueba (.json):**

Crea los archivos inst\_10.json, inst\_15.json, inst\_20.json e inst\_25.json en data/:

```bash

python experiments/generate\_instances.py

```

**3. Ejecutar los algoritmos sobre una instancia concreta:**

```bash

python main.py --instance data/inst\_10.json --algo all

```
    --instance: ruta al archivo JSON (por defecto data/inst\_10.json).
    --algo: algoritmo a ejecutar (all, geo, meta, bb).
    --bb-timeout: tiempo máximo en segundos para Branch-and-Bound (por defecto 15.0).

**4. Ejecutar el benchmark completo (5 réplicas) y generar las gráficas:**

```bash
python -m experiments.run\_experiments
```
Este comando guarda las métricas agregadas en results/metrics.csv y genera las gráficas:

    results\1_tiempo_vs_N.png
    results\2_hipervolumen.png
    results\3_diversidad\pareto.png
    results\mapa_ruta_N15.png
### Opción B: Ejecución automatizada mediante Makefile

Si dispones de make instalado en tu sistema:
```bash
    make setup      # Instala dependencias (numpy y matplotlib)
    make instances  # Genera las 4 instancias .json en data/
    make run        # Ejecuta los 3 algoritmos sobre data/inst\_10.json
    make exp        # Ejecuta las 5 réplicas experimentales y genera resultados/gráficas
    make clean      # Elimina los archivos generados en results/
```
