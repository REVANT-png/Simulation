# import traci
# import time
# import xml.etree.ElementTree as ET

# class DynamicTrafficController:
#     def __init__(self):
#         # Traffic light parameters
#         self.tl_id = "J1"
#         self.edges = ["E0", "E2", "E3"]  # Three incoming edges
#         self.lanes = {
#             "E0": ["E0_0", "E0_1", "E0_2", "E0_3"],
#             "E2": ["E2_0", "E2_1", "E2_2", "E2_3"], 
#             "E3": ["E3_0", "E3_1", "E3_2", "E3_3"]
#         }

#         # Traffic light phases mapping
#         self.phases = {
#             "E2": 0,  # E2 -> E1 (left turn) - Green phase
#             "E0": 1,  # E0 -> E1 (right turn) - Green phase  
#             "E3": 2   # E3 -> E1 (straight) - Green phase
#         }

#         # Timing parameters
#         self.min_phase_duration = 15  # Minimum green time
#         self.max_phase_duration = 45  # Maximum green time
#         self.yellow_duration = 3
#         self.red_duration = 2

#         # Traffic density thresholds
#         self.low_traffic_threshold = 5
#         self.high_traffic_threshold = 15

#     def get_edge_vehicle_count(self, edge_id):
#         """Get total number of vehicles on an edge"""
#         total_vehicles = 0
#         for lane_id in self.lanes[edge_id]:
#             total_vehicles += traci.lane.getLastStepVehicleNumber(lane_id)
#         return total_vehicles

#     def get_edge_waiting_time(self, edge_id):
#         """Get average waiting time for vehicles on an edge"""
#         total_waiting_time = 0
#         vehicle_count = 0

#         for lane_id in self.lanes[edge_id]:
#             vehicles = traci.lane.getLastStepVehicleIDs(lane_id)
#             for veh_id in vehicles:
#                 waiting_time = traci.vehicle.getAccumulatedWaitingTime(veh_id)
#                 total_waiting_time += waiting_time
#                 vehicle_count += 1

#         return total_waiting_time / max(vehicle_count, 1)

#     def calculate_phase_duration(self, edge_id):
#         """Calculate optimal phase duration based on traffic density"""
#         vehicle_count = self.get_edge_vehicle_coun

import traci
import time
import sys

class DynamicTrafficController:
    def __init__(self, tl_id="J1"):
        # must match the network lanes/order (12 lanes -> 12 chars in state)
        self.tl_id = tl_id

        # Approaches in the order you want to serve (must match tl state mapping)
        # In your network the incoming edges are E2, E0, E3 (verify ordering if different)
        self.approaches = ["E2", "E0", "E3"]

        # lanes per edge (must match network lane IDs)
        self.lanes = {
            "E0": ["E0_0", "E0_1", "E0_2", "E0_3"],
            "E2": ["E2_0", "E2_1", "E2_2", "E2_3"],
            "E3": ["E3_0", "E3_1", "E3_2", "E3_3"],
        }

        # Map approach -> target phase state string (12 chars as in net)
        # These strings must match the lane order in your net tlLogic.
        # Adjust these if your lane order in the net is different.
        self.phase_states = {
            "E2": "GGGGrrrrrrrr",   # give green to E2's 4 lanes
            "E0": "rrrrGGGGrrrr",   # give green to E0's 4 lanes
            "E3": "rrrrrrrrGGGG",   # give green to E3's 4 lanes
        }

        # yellow states (derived automatically: replace G->y for green lanes)
        self.yellow_states = {
            k: self._derive_yellow_state(v) for k, v in self.phase_states.items()
        }

        # timing parameters (seconds)
        self.min_green = 15
        self.max_green = 45
        self.yellow_duration = 3

        # thresholds (vehicles)
        self.low_threshold = 5
        self.high_threshold = 15

    def _derive_yellow_state(self, green_state):
        # convert G -> y in the green positions, keep others as 'r'
        result = []
        for ch in green_state:
            if ch.upper() == 'G':
                result.append('y')   # yellow for green lanes
            else:
                result.append('r')
        return ''.join(result)

    def get_edge_vehicle_count(self, edge_id):
        """Total vehicles currently on an edge (sum across lanes)."""
        if edge_id not in self.lanes:
            return 0
        total = 0
        for lane in self.lanes[edge_id]:
            try:
                total += traci.lane.getLastStepVehicleNumber(lane)
            except traci.TraCIException:
                # lane not present in simulation
                pass
        return total

    def get_edge_avg_waiting_time(self, edge_id):
        """Average accumulated waiting time of vehicles on an edge."""
        if edge_id not in self.lanes:
            return 0.0
        total_wait = 0.0
        count = 0
        for lane in self.lanes[edge_id]:
            try:
                vehs = traci.lane.getLastStepVehicleIDs(lane)
            except traci.TraCIException:
                vehs = []
            for v in vehs:
                try:
                    total_wait += traci.vehicle.getAccumulatedWaitingTime(v)
                    count += 1
                except traci.TraCIException:
                    pass
        return (total_wait / count) if count > 0 else 0.0

    def calculate_green_duration(self, edge_id):
        """Calculate a dynamic green duration based on vehicle count (simple linear rule)."""
        count = self.get_edge_vehicle_count(edge_id)

        # simple rule: scale linearly between min and max
        if count <= self.low_threshold:
            duration = self.min_green
        elif count >= self.high_threshold:
            duration = self.max_green
        else:
            # interpolation
            frac = (count - self.low_threshold) / max(1, (self.high_threshold - self.low_threshold))
            duration = int(self.min_green + frac * (self.max_green - self.min_green))
        return max(self.min_green, min(self.max_green, duration))

    def set_tl_state(self, state_string):
        """Set the TLS to an explicit red/yellow/green state string (length must match)."""
        try:
            traci.trafficlight.setRedYellowGreenState(self.tl_id, state_string)
        except Exception as e:
            print(f"[ERROR] Could not set TLS state: {e}")

    def run(self, sim_duration = 600):
        """Run controller for sim_duration seconds (simulation time)."""
        sim_time = 0

        # initial sync: ensure SUMO is running and tl exists
        try:
            tls_list = traci.trafficlight.getIDList()
        except Exception as e:
            print("[ERROR] TraCI not connected or SUMO not started.")
            raise

        if self.tl_id not in tls_list:
            print(f"[ERROR] TLS '{self.tl_id}' not present in simulation. Available: {tls_list}")
            return

        print("[INFO] Starting dynamic control loop for", sim_duration, "s")
        # main loop
        approach_index = 0
        while sim_time < sim_duration:
            approach = self.approaches[approach_index]
            green_state = self.phase_states.get(approach)
            yellow_state = self.yellow_states.get(approach)

            if not green_state:
                print(f"[WARN] No green state found for approach {approach}")
                approach_index = (approach_index + 1) % len(self.approaches)
                continue

            # compute green duration dynamically
            green_dur = self.calculate_green_duration(approach)
            print(f"[INFO t={sim_time}] Approach {approach} -> vehicles={self.get_edge_vehicle_count(approach)}, green={green_dur}s")

            # set green
            self.set_tl_state(green_state)
            # step simulation for green duration
            for _ in range(green_dur):
                traci.simulationStep()
                sim_time += 1
                if sim_time >= sim_duration:
                    break

            if sim_time >= sim_duration:
                break

            # set yellow
            if self.yellow_duration > 0:
                self.set_tl_state(yellow_state)
                for _ in range(self.yellow_duration):
                    traci.simulationStep()
                    sim_time += 1
                    if sim_time >= sim_duration:
                        break

            # after yellow, everything goes to red momentarily (optional)
            # we'll just advance one step before next approach
            traci.simulationStep()
            sim_time += 1

            # next approach
            approach_index = (approach_index + 1) % len(self.approaches)

        print("[INFO] Controller finished. Closing TraCI connection.")
        traci.close()


if __name__ == "__main__":
    # Typical pattern: start SUMO externally or start it from script.
    # Example (start SUMO-GUI from Python) - uncomment and adapt path if you want to start SUMO here:
    #
    # import os
    # SUMO_BINARY = "sumo-gui"  # or "sumo"
    # sumo_cmd = [SUMO_BINARY, "-c", "your_config.sumocfg", "--start"]
    # traci.start(sumo_cmd)
    #
    # Or run SUMO externally with TraCI server and then run this script.
    if len(sys.argv) >= 2 and sys.argv[1] == "--start-sumo":
        # OPTIONAL: user decides to start SUMO from this script
        import os
        SUMO_BINARY = "sumo-gui"
        sumo_cfg = "run.sumocfg"  # change if your config name differs
        traci.start([SUMO_BINARY, "-c", sumo_cfg, "--start"])
    else:
        # If SUMO already started externally: connect to default TraCI port
        try:
            traci.connect(port=8814)
        except Exception as e:
            print("[ERROR] Could not connect to TraCI:", e)
            print("Start SUMO with: sumo-gui -c run.sumocfg --remote-port 8813")
            sys.exit(1)

    controller = DynamicTrafficController(tl_id="J1")
    controller.run(sim_duration=600)