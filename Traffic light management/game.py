import os
import sys
import time
import numpy as np
import matplotlib.pyplot as plt
import itertools

# SUMO setup
tools = os.path.join(os.environ["SUMO_HOME"], "tools")
sys.path.append(tools)
from sumolib import checkBinary
import traci

# Game theory agent using simplified epsilon-Nash approach
class NashGameTheoryAgent:
    def __init__(self, junctions, n_actions=4):
        self.junctions = junctions
        self.n_actions = n_actions
        self.prev_actions = {j: 0 for j in junctions}

    def choose_action(self, state, inflow, outflow, junction_number):
        queue_diff = inflow - outflow
        weights = np.array([max(0.1, 1.0 / (q + 1)) for q in state])
        weights = weights / np.sum(weights)
        action = int(np.argmax(weights))
        self.prev_actions[junction_number] = action
        return action

def get_vehicle_numbers(lanes):
    vehicle_per_lane = dict()
    for l in lanes:
        vehicle_per_lane[l] = 0
        for k in traci.lane.getLastStepVehicleIDs(l):
            if traci.vehicle.getLanePosition(k) > 10:
                vehicle_per_lane[l] += 1
    return vehicle_per_lane

def get_waiting_time(lanes):
    return sum(traci.lane.getWaitingTime(lane) for lane in lanes)

def get_lane_flow(lanes):
    inflow = 0
    outflow = 0
    for l in lanes:
        inflow += traci.lane.getLastStepVehicleNumber(l)
        outflow += traci.lane.getLastStepHaltingNumber(l)
    return inflow, outflow

def phaseDuration(junction, phase_time, phase_state):
    traci.trafficlight.setRedYellowGreenState(junction, phase_state)
    traci.trafficlight.setPhaseDuration(junction, phase_time)

def run(model_name, epochs, steps, train=True):
    best_time = np.inf
    total_time_list = []
    wait_history = []

    traci.start([checkBinary("sumo"), "-c", "configuration.sumocfg", "--tripinfo-output", "tripinfo.xml"])
    all_junctions = traci.trafficlight.getIDList()
    junction_numbers = list(range(len(all_junctions)))
    brain = NashGameTheoryAgent(junctions=junction_numbers, n_actions=4)

    print("Using NashGameTheoryAgent (ε-Nash style logic)")

    epoch_waits = []
    for junction in all_junctions:
        lanes = traci.trafficlight.getControlledLanes(junction)
        wait_time = get_waiting_time(lanes)
        epoch_waits.append(wait_time)
    wait_history.append(epoch_waits)
    traci.close()

    for e in range(epochs):
        traci.start([checkBinary("sumo"), "-c", "configuration.sumocfg", "--tripinfo-output", "tripinfo.xml"])

        print(f"epoch: {e}")
        step = 0
        total_time = 0
        min_duration = 5

        traffic_lights_time = dict()
        prev_vehicles_per_lane = dict()
        prev_action = dict()
        all_lanes = []

        select_lane = [
            ["yyyrrrrrrrrr", "GGGrrrrrrrrr"],
            ["rrryyyrrrrrr", "rrrGGGrrrrrr"],
            ["rrrrrryyyrrr", "rrrrrrGGGrrr"],
            ["rrrrrrrrryyy", "rrrrrrrrrGGG"],
        ]

        for junction_number, junction in enumerate(all_junctions):
            traffic_lights_time[junction] = 0
            prev_vehicles_per_lane[junction_number] = [0] * 4
            all_lanes.extend(traci.trafficlight.getControlledLanes(junction))

        while step <= steps:
            traci.simulationStep()
            for junction_number, junction in enumerate(all_junctions):
                controled_lanes = traci.trafficlight.getControlledLanes(junction)
                waiting_time = get_waiting_time(controled_lanes)
                total_time += waiting_time

                if traffic_lights_time[junction] == 0:
                    vehicles_per_lane = get_vehicle_numbers(controled_lanes)
                    inflow, outflow = get_lane_flow(controled_lanes)
                    state_ = list(vehicles_per_lane.values())
                    prev_vehicles_per_lane[junction_number] = state_
                    lane = brain.choose_action(state_, inflow, outflow, junction_number)
                    prev_action[junction_number] = lane
                    phaseDuration(junction, 6, select_lane[lane][0])
                    phaseDuration(junction, min_duration + 10, select_lane[lane][1])
                    traffic_lights_time[junction] = min_duration + 10
                else:
                    traffic_lights_time[junction] -= 1
            step += 1

        print("total_time", total_time)
        total_time_list.append(total_time)
        wait_epoch = []
        for junction in all_junctions:
            lanes = traci.trafficlight.getControlledLanes(junction)
            wait_time = get_waiting_time(lanes)
            wait_epoch.append(wait_time)
        wait_history.append(wait_epoch)

        traci.close()
        sys.stdout.flush()
        if not train:
            break

    if train:
        plt.plot(list(range(len(total_time_list))), total_time_list)
        plt.xlabel("epochs")
        plt.ylabel("total time")
        os.makedirs("plots", exist_ok=True)
        plt.savefig(f'plots/time_vs_epoch_{model_name}.png')
        plt.show()

    return total_time_list[-1]

def run_fixed_strategy(steps):
    traci.start([checkBinary("sumo"), "-c", "configuration.sumocfg", "--tripinfo-output", "tripinfo_fixed.xml"])
    total_time = 0
    all_junctions = traci.trafficlight.getIDList()

    for step in range(steps):
        traci.simulationStep()
        for junction in all_junctions:
            lanes = traci.trafficlight.getControlledLanes(junction)
            total_time += get_waiting_time(lanes)
            phaseDuration(junction, 6, "GGGrrrrrrrrr")
            phaseDuration(junction, 60, "yyyrrrrrrrrr")

    traci.close()
    return total_time

class Options:
    model_name = "model_city"
    train = True
    epochs = 5
    steps = 500

options = Options()

if __name__ == "__main__":
    print("Running Game Theory Strategy...")
    game_theory_time = run(
        model_name=options.model_name,
        epochs=options.epochs,
        steps=options.steps,
        train=options.train,
    )

    print("Running Fixed Duration (60s) Strategy...")
    fixed_duration_time = run_fixed_strategy(options.steps)

    strategies = ['Fixed Time', 'Game Theory']
    total_times = [fixed_duration_time, game_theory_time]

    plt.figure(figsize=(8, 5))
    bars = plt.bar(strategies, total_times, color=['skyblue', 'lightgreen'])

    for bar in bars:
        yval = bar.get_height()
        plt.text(bar.get_x() + bar.get_width()/2, yval + 10000, f'{yval:.0f}', ha='center', va='bottom')

    plt.title('Comparison of Traffic Light Strategies')
    plt.ylabel('Total Travel Time')
    plt.grid(axis='y', linestyle='--', alpha=0.5)
    plt.tight_layout()
    os.makedirs("plots", exist_ok=True)
    plt.savefig("plots/strategy_comparison.png")
    plt.show()
