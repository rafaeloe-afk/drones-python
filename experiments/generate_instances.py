import json
import math
import os
import random

def point_in_poly(x, y, poly):
    inside = False
    n = len(poly)
    p1x, p1y = poly[0]
    for i in range(n + 1):
        p2x, p2y = poly[i % n]
        if y > min(p1y, p2y) and y <= max(p1y, p2y) and x <= max(p1x, p2x):
            if p1y != p2y:
                xinters = (y - p1y) * (p2x - p1x) / (p2y - p1y) + p1x
            if p1x == p2x or x <= xinters:
                inside = not inside
        p1x, p1y = p2x, p2y
    return inside

def generate_instance(n_targets, seed=42):
    rng = random.Random(seed + n_targets)
    # 3 polígonos no-fly fijos en zonas estratégicas del mapa 100x100
    no_fly_zones = [
        [[22.0, 22.0], [38.0, 22.0], [38.0, 38.0], [22.0, 38.0]],
        [[60.0, 25.0], [78.0, 25.0], [70.0, 45.0]],
        [[35.0, 62.0], [58.0, 62.0], [58.0, 78.0], [35.0, 78.0]]
    ]
    
    # Zona de alto riesgo (simula área densamente poblada)
    risk_center = (75.0, 75.0)

    def valid_point(x, y):
        for poly in no_fly_zones:
            # Margen de seguridad
            if point_in_poly(x, y, poly):
                return False
        return True

    hub = {"id": 0, "x": 10.0, "y": 10.0, "type": "hub"}
    
    # 3 estaciones de recarga distribuidas
    chargers = [
        {"id": 1, "x": 15.0, "y": 80.0, "type": "charger"},
        {"id": 2, "x": 50.0, "y": 48.0, "type": "charger"},
        {"id": 3, "x": 85.0, "y": 15.0, "type": "charger"},
    ]

    targets = []
    curr_id = 4
    while len(targets) < n_targets:
        x = round(rng.uniform(5.0, 95.0), 2)
        y = round(rng.uniform(5.0, 95.0), 2)
        if valid_point(x, y) and math.hypot(x - hub["x"], y - hub["y"]) > 5.0:
            targets.append({"id": curr_id, "x": x, "y": y, "type": "target"})
            curr_id += 1

    return {
        "name": f"instance_N{n_targets}",
        "battery_capacity": 160.0,
        "battery_rate": 1.0,  # consumo por unidad de distancia
        "risk_zone_center": list(risk_center),
        "hub": hub,
        "chargers": chargers,
        "targets": targets,
        "no_fly_zones": no_fly_zones
    }

if __name__ == "__main__":
    os.makedirs("data", exist_ok=True)
    for n in [10, 15, 20, 25]:
        inst = generate_instance(n)
        with open(f"data/inst_{n}.json", "w", encoding="utf-8") as f:
            json.dump(inst, f, indent=2)
    print("Instancias generadas en data/: inst_10.json, inst_15.json, inst_20.json, inst_25.json")