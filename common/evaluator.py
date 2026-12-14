def evaluate_tour(target_order, instance, dist_matrix):
    """
    Evalúa una permutación de IDs de targets [t1, t2, ...], insertando
    estaciones de recarga cuando la batería no alcanza para llegar al siguiente
    destino + su estación más cercana.
    Devuelve: (distancia_total, riesgo_total, num_recargas, secuencia_nodos) o None si infactible.
    """
    hub_id = instance["hub"]["id"]
    charger_ids = [c["id"] for c in instance["chargers"]]
    max_batt = instance["battery_capacity"]

    curr = hub_id
    batt = max_batt
    tot_d, tot_r, recharges = 0.0, 0.0, 0
    full_seq = [hub_id]

    route_targets = list(target_order) + [hub_id]

    for nxt in route_targets:
        if (curr, nxt) not in dist_matrix:
            return None
        d_nxt, r_nxt, b_nxt = dist_matrix[(curr, nxt)]
        
        # Reserva mínima desde nxt hacia la estación más cercana (o hub si nxt ya es hub)
        if nxt == hub_id:
            min_reserve = 0.0
        else:
            min_reserve = min(dist_matrix[(nxt, c)][2] for c in charger_ids if (nxt, c) in dist_matrix)

        if batt < b_nxt + min_reserve:
            # Buscar mejor estación alcanzable desde curr
            best_c = None
            best_score = float("inf")
            for c in charger_ids:
                if (curr, c) in dist_matrix and (c, nxt) in dist_matrix:
                    dc, rc, bc = dist_matrix[(curr, c)]
                    if bc <= batt:
                        d_after = dist_matrix[(c, nxt)][0]
                        if dc + d_after < best_score:
                            best_score = dc + d_after
                            best_c = c
            if best_c is None:
                return None  # Infactible por batería
            dc, rc, bc = dist_matrix[(curr, best_c)]
            tot_d += dc
            tot_r += rc
            batt = max_batt
            recharges += 1
            curr = best_c
            full_seq.append(best_c)
            d_nxt, r_nxt, b_nxt = dist_matrix[(curr, nxt)]

        if batt < b_nxt:
            return None

        tot_d += d_nxt
        tot_r += r_nxt
        batt -= b_nxt
        curr = nxt
        full_seq.append(nxt)

    return (tot_d, tot_r, recharges, full_seq)