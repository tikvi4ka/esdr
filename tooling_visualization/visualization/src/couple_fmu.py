#!/usr/bin/env python3
"""
Validates BaseUnit.fmu / ToolController.fmu by driving them through their
actual FMI2 interface (fmi2Instantiate/fmi2DoStep/fmi2SetXxx/fmi2GetXxx via
fmpy), not raw subprocess pipes. Same open-drain bus-AND coupling loop as
couple_cosim.py - this is the test that proves the FMI wrapper layer itself
is correct, not just that it compiles.

Requires: pip install fmpy
"""

import argparse
import sys

from fmpy import read_model_description, extract
from fmpy.fmi2 import FMU2Slave

CLK_PERIOD = 20e-9  # 20 ns, must match CLK_PERIOD_S in both *_fmi.c files
SYS_STATE_NAMES = {0: "Idle", 1: "Running", 2: "Paused", 3: "Finished", 4: "Error"}

# Value references - must match BaseUnit_modelDescription.xml / ToolController_modelDescription.xml
BU_VR = dict(trigger=0, cmd_type=1, seq_id=2, sda_bus_in=3,
             scl_o=4, sda_drive_o=5, uart_busy=6,
             sys_state=7, active_seq=8, error_code=9, tool_flags=10)

TC_VR = dict(scl_bus_in=0, sda_bus_in=1, dig_in=2, adc0=3, adc1=4, adc2=5, adc3=6,
             sda_drive_o=7, dig_out=8,
             pwm1_a=9, pwm1_b=10, pwm1_c=11, pwm2_a=12, pwm2_b=13, pwm2_c=14)


def load_fmu(path, instance_name):
    model_description = read_model_description(path)
    unzipdir = extract(path)
    fmu = FMU2Slave(
        guid=model_description.guid,
        unzipDirectory=unzipdir,
        modelIdentifier=model_description.coSimulation.modelIdentifier,
        instanceName=instance_name,
    )
    fmu.instantiate()
    fmu.setupExperiment(startTime=0.0)
    fmu.enterInitializationMode()
    fmu.exitInitializationMode()
    return fmu


def main():
    ap = argparse.ArgumentParser(description="Validate BaseUnit.fmu / ToolController.fmu via real FMI2 calls")
    ap.add_argument("bu_fmu", nargs="?", default="BaseUnit.fmu")
    ap.add_argument("tc_fmu", nargs="?", default="ToolController.fmu")
    ap.add_argument("--seq-id", type=int, default=3)
    ap.add_argument("--cmd-type", type=int, default=1)
    ap.add_argument("--max-rounds", type=int, default=200_000)
    ap.add_argument("--plot", type=str, default=None,
                     help="Save a plot of the coupled run to this PNG file (e.g. --plot run.png)")
    ap.add_argument("--csv", type=str, default=None,
                     help="Also dump the full per-round history to this CSV file")
    args = ap.parse_args()

    print(f"Loading {args.bu_fmu} ...")
    bu = load_fmu(args.bu_fmu, "BaseUnit")
    print(f"Loading {args.tc_fmu} ...")
    tc = load_fmu(args.tc_fmu, "ToolController")

    bus_sda = True
    scl_prev = True
    t = 0.0

    total_rounds = 0
    triggered = False
    last_sys_state = None

    history = {
        "t": [], "round": [], "sys_state": [], "active_seq": [], "error_code": [],
        "uart_busy": [], "bu_scl": [], "bu_sda_drive": [], "tc_sda_drive": [],
        "bus_sda": [], "dig_out": [],
    }

    print(f"Sending cmd_type={args.cmd_type} seq_id={args.seq_id} ...")
    print("Single-cycle stepping (communicationStepSize = 20ns), matching the")
    print("proven-correct couple_cosim.py behavior. Expect ~110k rounds.")

    try:
        while total_rounds < args.max_rounds:
            total_rounds += 1
            trigger = (not triggered)
            triggered = True

            bu.setBoolean([BU_VR["trigger"]], [trigger])
            bu.setInteger([BU_VR["cmd_type"], BU_VR["seq_id"]], [args.cmd_type, args.seq_id])
            bu.setBoolean([BU_VR["sda_bus_in"]], [bus_sda])
            bu.doStep(currentCommunicationPoint=t, communicationStepSize=CLK_PERIOD)

            bu_scl = bu.getBoolean([BU_VR["scl_o"]])[0]
            bu_sda_drive = bu.getBoolean([BU_VR["sda_drive_o"]])[0]
            uart_busy = bu.getBoolean([BU_VR["uart_busy"]])[0]
            sys_state = bu.getInteger([BU_VR["sys_state"]])[0]
            active_seq = bu.getInteger([BU_VR["active_seq"]])[0]
            error_code = bu.getInteger([BU_VR["error_code"]])[0]

            if sys_state != last_sys_state:
                name = SYS_STATE_NAMES.get(sys_state, "?")
                print(f"[round {total_rounds}] sys_state -> {sys_state} ({name}), "
                      f"active_seq={active_seq}, error_code={error_code}")
                last_sys_state = sys_state

            tc.setBoolean([TC_VR["scl_bus_in"], TC_VR["sda_bus_in"]], [scl_prev, bus_sda])
            tc.setInteger([TC_VR["dig_in"]], [0])
            tc.setReal([TC_VR["adc0"], TC_VR["adc1"], TC_VR["adc2"], TC_VR["adc3"]], [0.0, 0.0, 0.0, 0.0])
            tc.doStep(currentCommunicationPoint=t, communicationStepSize=CLK_PERIOD)

            tc_sda_drive = tc.getBoolean([TC_VR["sda_drive_o"]])[0]
            dig_out = tc.getInteger([TC_VR["dig_out"]])[0]

            bus_sda = bool(bu_sda_drive) and bool(tc_sda_drive)

            history["t"].append(t)
            history["round"].append(total_rounds)
            history["sys_state"].append(sys_state)
            history["active_seq"].append(active_seq)
            history["error_code"].append(error_code)
            history["uart_busy"].append(int(uart_busy))
            history["bu_scl"].append(int(bu_scl))
            history["bu_sda_drive"].append(int(bu_sda_drive))
            history["tc_sda_drive"].append(int(tc_sda_drive))
            history["bus_sda"].append(int(bus_sda))
            history["dig_out"].append(dig_out)

            scl_prev = bu_scl
            t += CLK_PERIOD

            if sys_state in (3, 4) and total_rounds > 1:
                for _ in range(50):
                    bu.setBoolean([BU_VR["trigger"]], [False])
                    bu.setBoolean([BU_VR["sda_bus_in"]], [bus_sda])
                    bu.doStep(currentCommunicationPoint=t, communicationStepSize=CLK_PERIOD)
                    t += CLK_PERIOD
                break
        else:
            print(f"WARNING: hit max-rounds ({args.max_rounds}) without reaching a terminal state")

    finally:
        for fmu in (bu, tc):
            try:
                fmu.terminate()
                fmu.freeInstance()
            except Exception as e:
                print(f"cleanup warning: {e}", file=sys.stderr)

    print()
    print(f"Final sys_state: {last_sys_state} ({SYS_STATE_NAMES.get(last_sys_state, '?')})")
    print(f"Total rounds: {total_rounds}")

    if args.csv:
        import csv
        with open(args.csv, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(history.keys())
            writer.writerows(zip(*history.values()))
        print(f"Wrote {args.csv} ({total_rounds} rows)")

    if args.plot:
        import matplotlib.pyplot as plt

        fig, axes = plt.subplots(4, 1, figsize=(12, 9), sharex=False)

        # Panel 1: sys_state over the WHOLE run (the headline result)
        axes[0].step(history["round"], history["sys_state"], where="post")
        axes[0].set_ylabel("sys_state")
        axes[0].set_yticks(list(SYS_STATE_NAMES.keys()))
        axes[0].set_yticklabels([f"{k} {v}" for k, v in SYS_STATE_NAMES.items()])
        axes[0].set_title(f"BaseUnit.fmu + ToolController.fmu coupled run "
                           f"(cmd_type={args.cmd_type}, seq_id={args.seq_id})")
        axes[0].grid(True, alpha=0.3)

        # Panel 2: dig_out over the whole run
        axes[1].step(history["round"], history["dig_out"], where="post", color="tab:orange")
        axes[1].set_ylabel("dig_out (TC)")
        axes[1].grid(True, alpha=0.3)

        # Panel 3+4: zoomed-in bus activity - full run would be an unreadable
        # blur at this many points, so show only the first N rounds of
        # actual I2C activity (first bus transaction).
        try:
            first_running = history["sys_state"].index(1)
        except ValueError:
            first_running = 0
        zoom_start = first_running
        zoom_end = min(zoom_start + 2000, total_rounds)

        rounds_zoom = history["round"][zoom_start:zoom_end]
        axes[2].step(rounds_zoom, history["bu_scl"][zoom_start:zoom_end], where="post", label="bu_scl")
        axes[2].step(rounds_zoom, history["bus_sda"][zoom_start:zoom_end], where="post", label="bus_sda")
        axes[2].set_ylabel("I2C bus")
        axes[2].set_yticks([0, 1])
        axes[2].legend(loc="upper right")
        axes[2].grid(True, alpha=0.3)
        axes[2].set_title(f"Zoomed I2C bus activity (rounds {zoom_start}-{zoom_end})")

        axes[3].step(rounds_zoom, history["bu_sda_drive"][zoom_start:zoom_end], where="post", label="bu_sda_drive")
        axes[3].step(rounds_zoom, history["tc_sda_drive"][zoom_start:zoom_end], where="post", label="tc_sda_drive")
        axes[3].set_ylabel("SDA drives")
        axes[3].set_xlabel("round (1 round = 20ns)")
        axes[3].set_yticks([0, 1])
        axes[3].legend(loc="upper right")
        axes[3].grid(True, alpha=0.3)

        plt.tight_layout()
        plt.savefig(args.plot, dpi=150)
        print(f"Wrote {args.plot}")


if __name__ == "__main__":
    main()