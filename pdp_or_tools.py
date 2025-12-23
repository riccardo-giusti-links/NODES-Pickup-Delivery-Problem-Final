from ortools.constraint_solver import pywrapcp
from ortools.constraint_solver import routing_enums_pb2
import time
import pandas as pd
import math
import os

def solve(data):
    # ---------------------------
    # Create routing model
    # ---------------------------
    manager = pywrapcp.RoutingIndexManager(
        len(data['distance_matrix']), data['num_vehicles'], data['depot']
    )
    routing = pywrapcp.RoutingModel(manager)
    
    # ---------------------------
    # Define distance callback
    # ---------------------------
    def distance_callback(from_index, to_index):
        from_node = manager.IndexToNode(from_index)
        to_node = manager.IndexToNode(to_index)
        return data['distance_matrix'][from_node][to_node]
    
    transit_callback_index = routing.RegisterTransitCallback(distance_callback)
    routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)
    
    # ---------------------------
    # Add Distance dimension
    # ---------------------------
    routing.AddDimension(
        transit_callback_index,
        0,      # no waiting time at nodes
        data['max_travel_distance_vehicle'],   # max distance per vehicle
        True,   # start cumul to zero
        "Distance"
    )
    distance_dimension = routing.GetDimensionOrDie("Distance")
    
    # ---------------------------
    # Add Pickup and Delivery constraints
    # ---------------------------
    flag_tollerance = True
    for pickup, delivery in data['pickups_deliveries']:

        pickup_index = manager.NodeToIndex(pickup)
        delivery_index = manager.NodeToIndex(delivery)
        routing.AddPickupAndDelivery(pickup_index, delivery_index)
        routing.solver().Add(
            routing.VehicleVar(pickup_index) == routing.VehicleVar(delivery_index)
        )
        routing.solver().Add(
            distance_dimension.CumulVar(pickup_index) <= distance_dimension.CumulVar(delivery_index)
        )

        if 'user_tollerance' in data:
            time_with_car = data['distance_matrix'][pickup_index][delivery_index]*data['velocity']/data['car_velocity']
            max_travel_time = math.ceil(time_with_car + 
                                        min(15, data['user_tollerance']*time_with_car))
            print('max travel time', {max_travel_time}, pickup, delivery)
            routing.solver().Add(
                distance_dimension.CumulVar(delivery_index) - distance_dimension.CumulVar(pickup_index) <= max_travel_time
            )
            if flag_tollerance:
                print("Added user tollerance constraints")
                flag_tollerance = False  # Only print once
        else:
            if flag_tollerance:
                print("Skipping user tollerance constraints: data has no 'user_tollerance' field")  
                flag_tollerance = False  # Only print once  
                
    
    # ---------------------------
    # Demand parameters
    # ---------------------------
    # skip if demand or capacity is not defined in data
    if 'demands' in data and 'vehicle_capacities' in data:
        # 1. Define demand callback
        def demand_callback(from_index):
            from_node = manager.IndexToNode(from_index)
            return data['demands'][from_node]
        
        demand_callback_index = routing.RegisterUnaryTransitCallback(demand_callback)
        
        # 2. Add capacity dimension
        routing.AddDimensionWithVehicleCapacity(
            demand_callback_index,
            0,  # null capacity slack
            data['vehicle_capacities'],  # list of vehicle capacities
            True,  # start cumul to zero
            'Capacity'
        )
        
        capacity_dimension = routing.GetDimensionOrDie('Capacity')
        print("Added demand and capacity constraints")
    else:
        print("Skipping capacity constraints: data has no 'demands' or 'vehicle_capacities'")

    # ---------------------------
    # Penalty for skipping demand
    # ---------------------------
    # Add disjunctions to allow dropping nodes (except depot) with node-specific penalties if available
    if 'penalties' in data:
        for node in range(len(data['nodes'])):
            if node == data['depot']:
                continue  # never drop depot
            index = manager.NodeToIndex(node)
            node_penalty = data['penalties'][node]
            routing.AddDisjunction([index], node_penalty)
        print("Added penalties for unsatisfied demand")
    else:
        print("Skipping unsatisfied demand penalties: data has no 'penalties' field")
        print("It's mandatory to satisfy all demand")

    print("Instance loaded")

    # ---------------------------
    # Search parameters
    # ---------------------------
    search_parameters = pywrapcp.DefaultRoutingSearchParameters()
    # search_parameters.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    search_parameters.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
    search_parameters.time_limit.seconds = 60
    search_parameters.log_search = True  # Abilita i log


    # ---------------------------
    # Solve and print solution
    # ---------------------------
    
    # Measure solving time manually
    start_time = time.time()
    solution = routing.SolveWithParameters(search_parameters)
    end_time = time.time()
    
    print(f"Solving time: {end_time - start_time:.2f} seconds")

    if solution:
        
        print(f"\n✅ Valore ottimo (distanza totale + penalità): {solution.ObjectiveValue()}")

        distance_dimension = routing.GetDimensionOrDie("Distance")
        capacity_dimension = routing.GetDimensionOrDie("Capacity")

        # === Output Excel ===
        righe_veicoli = []
        righe_unserved = []

        served_pickups = set()

        for vehicle_id in range(data['num_vehicles']):
            index = routing.Start(vehicle_id)
            cumulative_time = 0
            stop_number = 0

            while not routing.IsEnd(index):
                node_index = manager.IndexToNode(index)
                full_node_name = data['nodi_virtuali'][node_index]
                node_name = full_node_name.split('_')[0]
                next_index = solution.Value(routing.NextVar(index))
                load = solution.Value(capacity_dimension.CumulVar(next_index)) if not routing.IsEnd(next_index) else 0


                next_index = solution.Value(routing.NextVar(index))
                next_node_index = manager.IndexToNode(next_index)
                penalty = ""
                for idx, (pickup, delivery) in enumerate(data['pickups_deliveries']):
                    if node_index == pickup:
                        penalty = data['penalties'][idx]
                        break

                

                # Trova se è pickup o delivery e a quale richiesta appartiene
                label = ""
                for idx, (p, d) in enumerate(data['pickups_deliveries']):
                    if node_index == p:
                        label = f'P{idx}'
                    elif node_index == d:
                        label = f'D{idx}'

                righe_veicoli.append({
                    'Veicolo': vehicle_id,
                    'Stop #': stop_number,
                    'Comune': node_name,
                    'Domanda (P/D + id)': label,
                    'Tempo cumulato': cumulative_time,
                    'Load': load,
                    'Penalty': penalty
                })

                # Calcola distanza dell’arco (tempo tra i nodi)
                if not routing.IsEnd(next_index):
                    arc_distance = routing.GetArcCostForVehicle(index, next_index, vehicle_id)
                    cumulative_time += arc_distance
                else:
                    arc_distance = 0  # Ultimo nodo

                stop_number += 1
                index = next_index

        # === Pickup & Delivery non serviti ===
        penalty_totale = 0

        for idx, (pickup, delivery) in enumerate(data['pickups_deliveries']):
            served = False

            for vehicle_id in range(data['num_vehicles']):
                index = routing.Start(vehicle_id)
                route = []

                while not routing.IsEnd(index):
                    node = manager.IndexToNode(index)
                    route.append(node)
                    index = solution.Value(routing.NextVar(index))

                route.append(manager.IndexToNode(index))

                if pickup in route and delivery in route and route.index(pickup) < route.index(delivery):
                    served = True
                    break

            if not served:
                pickup_name = data['nodi_virtuali'][pickup]
                delivery_name = data['nodi_virtuali'][delivery]
                quantity = abs(data['demands'][pickup])
                penalty = data['penalties'][idx]
                penalty_totale += penalty

                righe_unserved.append({
                    'Tipo': 'Non servita',
                    'Pickup': pickup_name,
                    'Dropoff': delivery_name,
                    'Quantità': quantity,
                    'Penalità': penalty
                })

        if not righe_unserved:
            righe_unserved.append({'Tipo': 'Tutte servite', 'Pickup': '', 'Dropoff': '', 'Quantità': '', 'Penalità': ''})

        # === Scrivi file Excel ===
        num_vehicles = data['num_vehicles']
        capacity = data['vehicle_capacities'][0]  # basta il primo, sono tutti uguali
        
        name_file = f"output_{num_vehicles}v_{capacity}cap_{data['name']}"
        path_output = os.path.join(
            ".", "OR-Tools-Tests-main", "file_output", name_file
        )
        output_dir = os.path.join(".", "file_output")
        os.makedirs(output_dir, exist_ok=True)
        path_output = os.path.join(output_dir, name_file)

        writer = pd.ExcelWriter(path=path_output, engine="xlsxwriter")
        pd.DataFrame(righe_veicoli).to_excel(writer, sheet_name="Tour Veicoli", index=False)
        pd.DataFrame(righe_unserved).to_excel(writer, sheet_name="Domande Non Servite", index=False)
        writer.close()

        print("📄 File Excel salvato:", name_file)

    # if solution:
    #     print(f"\n✅ Valore ottimo (distanza totale + penalità): {solution.ObjectiveValue()}")

    #     distance_dimension = routing.GetDimensionOrDie("Distance")
    #     capacity_dimension = routing.GetDimensionOrDie('Capacity')

    #     served_pickups = set()

    #     for vehicle_id in range(data['num_vehicles']):
    #         index = routing.Start(vehicle_id)
    #         route = []
    #         route_distance = 0

    #         print(f"\n=== Veicolo {vehicle_id} ===")

    #         while not routing.IsEnd(index):
    #             node_index = manager.IndexToNode(index)
    #             node_name = data['nodi_virtuali'][node_index]
    #             load = solution.Value(capacity_dimension.CumulVar(index))

    #             next_index = solution.Value(routing.NextVar(index))
    #             next_node_index = manager.IndexToNode(next_index)
    #             if not routing.IsEnd(next_index):
    #                 arc_distance = routing.GetArcCostForVehicle(index, next_index, vehicle_id)
    #                 route.append(f"{node_name} (load={load}) --{arc_distance}--> ")
    #                 route_distance += arc_distance
    #             else:
    #                 route.append(f"{node_name} (load={load})")

    #             # Tracciamento pickup serviti
    #             for pickup, _ in data['pickups_deliveries']:
    #                 if node_index == pickup:
    #                     served_pickups.add(pickup)

    #             index = next_index

    #         node_index = manager.IndexToNode(index)
    #         node_name = data['nodi_virtuali'][node_index]
    #         route.append(f"{node_name} (end)")

    #         print("".join(route))
    #         print(f"🛣️  Distanza totale veicolo {vehicle_id}: {route_distance}")

    #    # === Pickup & Delivery non serviti ===
    #     print("\n📦 Domande NON servite:")
    #     penalty_totale = 0
    #     found = False

    #     for idx, (pickup, delivery) in enumerate(data['pickups_deliveries']):
    #         served = False

    #         for vehicle_id in range(data['num_vehicles']):
    #             index = routing.Start(vehicle_id)
    #             route = []

    #             while not routing.IsEnd(index):
    #                 node = manager.IndexToNode(index)
    #                 route.append(node)
    #                 index = solution.Value(routing.NextVar(index))

    #             # Aggiungo anche l'ultimo nodo (end)
    #             route.append(manager.IndexToNode(index))

    #             # Controlla se entrambi pickup e delivery sono nel tour e pickup viene prima di delivery
    #             if pickup in route and delivery in route:
    #                 if route.index(pickup) < route.index(delivery):
    #                     served = True
    #                     break

    #         if not served:
    #             pickup_name = data['nodi_virtuali'][pickup]
    #             delivery_name = data['nodi_virtuali'][delivery]
    #             quantity = abs(data['demands'][pickup])
    #             penalty = data['penalties'][idx]
    #             penalty_totale += penalty
    #             found = True
    #             print(f" - {pickup_name} → {delivery_name} | q={quantity} | penalità={penalty}")

    #     if not found:
    #         print("✅ Tutte le richieste sono state servite.")
    #     else:
    #         print(f"💰 Penalità totale domanda non servita: {penalty_totale}")




    else:
        print("❌ Nessuna soluzione trovata.")
    return manager, routing, solution