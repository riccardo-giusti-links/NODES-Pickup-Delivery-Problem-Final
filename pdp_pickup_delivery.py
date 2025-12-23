import pandas as pd
import os
import numpy as np
import pdp_or_tools as ort
from collections import defaultdict
import time

def DRT(file_excel, capacity, time, num_vehicles, tollerance):

    penality = 100000
    pen_under65 = 10*penality # penalità per richieste under 65
    pen_over65 = 20*penality  # penalità
    pen_over65M = 30*penality  # penalità per richieste over 65 con mascherina
    # === Parametri veicoli ===
    
    vehicle_capacities = [capacity] * num_vehicles
    if vehicle_capacities[0] == 8:
        velocity = 45
    else:
        velocity = 40

    car_velocity = 50    

    # === Caricamento dati ===
    df_prenotazioni = pd.read_excel(file_excel)
    if df_prenotazioni.empty:
        print("DataFrame delle prenotazioni è vuoto. Interrompo l'esecuzione.")
        return None, None, None
    df_distanze = pd.read_csv('edges_vallestura.csv')

    df_prenotazioni['pickup_comune'] = df_prenotazioni['pickup_comune'].str.strip().str.upper()
    df_prenotazioni['delivery_comune'] = df_prenotazioni['delivery_comune'].str.strip().str.upper()
    df_distanze['source'] = df_distanze['source'].str.strip().str.upper()
    df_distanze['target'] = df_distanze['target'].str.strip().str.upper()

    # 3. Estrai comuni usati
    comuni_usati = set(df_prenotazioni['pickup_comune']) | set(df_prenotazioni['delivery_comune'])

    # 4. Filtra distanze rilevanti
    df_distanze_f = df_distanze[
        df_distanze['source'].isin(comuni_usati) & df_distanze['target'].isin(comuni_usati)
    ]


    # === Creazione mappa comuni → id numerico ===
    comuni = sorted(set(df_prenotazioni['pickup_comune']) | set(df_prenotazioni['delivery_comune']))
    comune_to_id = {comune: i for i, comune in enumerate(comuni)}
    id_to_comune = {i: c for c, i in comune_to_id.items()}

    # === Costruzione matrice distanze ===


    # === Nodo per ogni richiesta ===
    nodi_virtuali = []
    demands = []
    pickups_deliveries = []
    penalties = []

    # mappa per costruire le distanze reali
    comuni_unici = sorted(set(df_prenotazioni['pickup_comune']) | set(df_prenotazioni['delivery_comune']))
    comune_to_base_id = {comune: i for i, comune in enumerate(comuni_unici)}

    # mappa (source, target) → distanza
    mappa_distanze = {}
    for _, row in df_distanze_f.iterrows():
        s, t = row['source'], row['target']
        d = int(row['length'])
        mappa_distanze[(s, t)] = d/(1000 * velocity)*60
        mappa_distanze[(t, s)] = d/(1000 * velocity)*60  # simmetrica

    # Aggiunta richieste come nodi distinti
    for idx, row in df_prenotazioni.iterrows():
        pickup_comune = row['pickup_comune']
        delivery_comune = row['delivery_comune']
        qty = int(row['quantity'])

        pickup_node = f"{pickup_comune}_P{idx}"
        delivery_node = f"{delivery_comune}_D{idx}"

        nodi_virtuali.append(pickup_node)
        demands.append(qty)

        nodi_virtuali.append(delivery_node)
        demands.append(-qty)

        pickups_deliveries.append((len(nodi_virtuali) - 2, len(nodi_virtuali) - 1))

        if row['type'] == 'under65':
            penalties.append(pen_under65)
            penalties.append(pen_under65)
        elif row['type'] == 'over65':
            penalties.append(pen_over65)
            penalties.append(pen_over65)    
        else:
            penalties.append(pen_over65M) 
            penalties.append(pen_over65M)   

    # Aggiungi il deposito
    depot_comune = 'DEMONTE'
    depot_node = f"{depot_comune}_DEPOT"
    depot_index = len(nodi_virtuali)
    nodi_virtuali.append(depot_node)
    demands.append(0)

    # === Matrice delle distanze con nodi virtuali ===
    N = len(nodi_virtuali)
    distance_matrix = np.full((N, N), fill_value=99999999, dtype=int)

    for i in range(N):
        for j in range(N):
            if i == j:
                distance_matrix[i][j] = 0
                continue

            ni, nj = nodi_virtuali[i], nodi_virtuali[j]
            ci, cj = ni.split('_')[0], nj.split('_')[0]

            if ci == cj:
                distance_matrix[i][j] = 0  # stesso comune → distanza 0
            elif (ci, cj) in mappa_distanze:
                distance_matrix[i][j] = mappa_distanze[(ci, cj)]


    depot = depot_index

    # === Data finale ===
    data = {
        'distance_matrix': distance_matrix.tolist(),
        'pickups_deliveries': pickups_deliveries,
        'demands': demands,
        'num_vehicles': num_vehicles,
        'vehicle_capacities': vehicle_capacities,
        'depot': depot,
        'nodi_virtuali': nodi_virtuali,
        'velocity': velocity,
        'car_velocity': car_velocity
        
    }


    data['max_travel_distance_vehicle'] = int(time * 60)
    data['nodes'] = range(len(data['distance_matrix']))
    data['penalties'] = penalties
    data['name'] = os.path.basename(file_excel)
    data['user_tollerance'] = tollerance  # tolleranza per il tempo di viaggio


    # Capacity constraints are skipped if data don't have 'demands' and 'vehicle_capacities' fields
    manager, routing, solution = ort.solve(data)

    return manager, routing, solution



folder_path = os.path.join(os.getcwd(), "file_input")


#DRT(folder_path, capacity=8, time = 2)
capacities = [8, 20]  # Capacità del veicolo
num_veicles = [1]
toll = 0.35

def processa_file(filepath):
    df = pd.read_excel(filepath)
    # return qualcosa se serve
    return df

# Cicla su tutti i file .xlsx nella cartella
start = time.time()
count = 0
for filename in os.listdir(folder_path):
    if filename.endswith(".xlsx"):
        filepath = os.path.join(folder_path, filename)
        df = processa_file(filepath)
        if not df.empty:
            print(f"📄Excel file: {filename}")
            print("Il DataFrame NON è vuoto")
            for capacity in capacities:
                for n in num_veicles:
                    slot_time = 0
                    # if 'time8_9' in filename:
                    #     time = 1
                    # elif 'time9_11' in filename:
                    #     time = 2 
                    if 'time8_9' in filename:
                        slot_time = 1  
                    else:
                        break
                    count += 1         
                    DRT(filepath, capacity=capacity, time=slot_time, num_vehicles=n, tollerance=toll)
            
        else:
            print(f"📄Excel file: {filename}")
            print("Il DataFrame è vuoto")
end = time.time()
print(f"Tempo totale di esecuzione: {end - start} secondi")
print(f"Totale file processati: {count}")



        
