#!/usr/bin/env python3
"""
Coupling harness for cosim_base_unit / cosim_tool_controller.

Drives both GHDL-compiled simulation executables as subprocesses over their
STEP/RESULT stdin/stdout protocol, implementing the open-drain I2C bus
(wired-AND of both sides' drive signals) between them.

Speed strategy:
  - While the Base Unit reports sys_state=0 (Idle) - i.e. during pure UART
    bit-banging, before any I2C activity starts - step BU alone in large
    chunks. TC isn't touched at all in this phase; its inputs are constant
    idle levels the whole time, so nothing is lost by not stepping it.
  - The moment sys_state becomes 1 (Running), switch to single-cycle
    lockstep, stepping BOTH sides every round and exchanging sda_drive
    values, until sys_state reaches a terminal value (3=Finished,
    4=Error). This is the resolution I2C bit-level activity actually needs.
  - Back to bulk stepping once terminal (nothing left to synchronize).

This is functionally a preview of what an FMI wrapper's fmi2DoStep logic
needs to do internally when driving two separately-compiled FMUs.
"""

import argparse
import shlex
import subprocess
import sys

SYS_STATE_NAMES = {0: "Idle", 1: "Running", 2: "Paused", 3: "Finished", 4: "Error"}


class CosimProcess:
    def __init__(self, command, label):
        # command may be a bare exe path ("cosim_base_unit.exe") or a full
        # command line ("ghdl -r --std=08 cosim_base_unit") for GHDL's
        # mcode backend, which doesn't produce a standalone executable and
        # must be run via `ghdl -r` directly.
        self.label = label
        self.proc = subprocess.Popen(
            shlex.split(command),
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
        )

    def step(self, *args):
        line = "STEP " + " ".join(str(a) for a in args)
        self.proc.stdin.write(line + "\n")
        self.proc.stdin.flush()

        # GHDL writes its own report/assertion messages (e.g. IEEE library
        # metavalue warnings) to the same stdout stream - skip over any
        # line that isn't our RESULT line rather than treating it as an
        # error.
        for _ in range(20):
            result = self.proc.stdout.readline()
            if not result:
                raise RuntimeError(f"{self.label}: process closed unexpectedly (check its stderr)")
            stripped = result.strip()
            if stripped.startswith("RESULT"):
                parts = stripped.split()
                return [int(p) if "." not in p else float(p) for p in parts[1:]]
            else:
                print(f"[{self.label} sim message] {stripped}", file=sys.stderr)

        raise RuntimeError(f"{self.label}: no RESULT line after 20 lines of simulator output")

    def quit(self):
        try:
            self.proc.stdin.write("QUIT\n")
            self.proc.stdin.flush()
        except (BrokenPipeError, OSError):
            pass
        self.proc.wait(timeout=5)


def main():
    ap = argparse.ArgumentParser(description="Couple cosim_base_unit and cosim_tool_controller")
    ap.add_argument("bu_exe", nargs="?", default="ghdl -r --std=08 cosim_base_unit --ieee-asserts=disable",
                     help="Command to run the BU sim (exe path, or 'ghdl -r --std=08 cosim_base_unit' for mcode)")
    ap.add_argument("tc_exe", nargs="?", default="ghdl -r --std=08 cosim_tool_controller --ieee-asserts=disable",
                     help="Command to run the TC sim (exe path, or 'ghdl -r --std=08 cosim_tool_controller' for mcode)")
    ap.add_argument("--seq-id", type=int, default=3, help="Sequence ID to START (default: 3)")
    ap.add_argument("--cmd-type", type=int, default=1, help="1=START 2=STOP 3=PAUSE 4=RESUME 16=STATUS_REQ 32=RESET_ERROR")
    ap.add_argument("--bulk-cycles", type=int, default=2000, help="Cycles per step while idle")
    ap.add_argument("--max-rounds", type=int, default=200_000, help="Safety cap on total rounds")
    ap.add_argument("--trace-rounds", type=int, default=0,
                     help="Print raw scl/sda values for the first N lockstep rounds (0=off)")
    args = ap.parse_args()

    bu = CosimProcess(args.bu_exe, "BU")
    tc = CosimProcess(args.tc_exe, "TC")

    bus_sda = 1     # idle/released
    scl_prev = 1    # idle/high - what TC should sample as scl_i this round
    dig_in = 0
    adc = (0.0, 0.0, 0.0, 0.0)

    total_rounds = 0
    lockstep = False
    triggered = False
    last_sys_state = None
    lockstep_round = 0

    print(f"Sending cmd_type={args.cmd_type} seq_id={args.seq_id} ...")

    try:
        while total_rounds < args.max_rounds:
            total_rounds += 1

            trigger = 1 if not triggered else 0
            n_cycles = 1 if lockstep else args.bulk_cycles

            # BU's step for this cycle uses bus_sda as it stood BEFORE this
            # edge (previous round's result) - matches real same-edge
            # sampling of the bus.
            bu_scl, bu_sda_drive, uart_busy, sys_state, active_seq, error_code, tool_flags = bu.step(
                n_cycles, trigger, args.cmd_type, args.seq_id, bus_sda
            )
            triggered = True

            if sys_state != last_sys_state:
                name = SYS_STATE_NAMES.get(sys_state, "?")
                print(f"[round {total_rounds}] sys_state -> {sys_state} ({name}), "
                      f"active_seq={active_seq}, error_code={error_code}")
                last_sys_state = sys_state

            if sys_state == 1 and not lockstep:
                print(f"[round {total_rounds}] entering single-cycle lockstep (I2C activity starting)")
                lockstep = True
            elif sys_state in (3, 4) and lockstep:
                print(f"[round {total_rounds}] leaving lockstep (sequence terminal)")
                lockstep = False

            if lockstep:
                lockstep_round += 1
                # TC samples scl/sda as they stood BEFORE this edge too
                # (scl_prev, bus_sda from the previous round) - NOT the
                # bu_scl value BU just produced this same round, which
                # would be one cycle early relative to a true shared clock.
                tc_sda_drive, dig_out, pwm1_a, pwm1_b, pwm1_c, pwm2_a, pwm2_b, pwm2_c = tc.step(
                    1, scl_prev, bus_sda, dig_in, *adc
                )
                bus_sda_new = bu_sda_drive & tc_sda_drive

                if lockstep_round <= args.trace_rounds:
                    print(f"  [trace {lockstep_round}] scl_prev={scl_prev} bus_sda_in={bus_sda} "
                          f"| bu_scl={bu_scl} bu_sda_drive={bu_sda_drive} tc_sda_drive={tc_sda_drive} "
                          f"-> bus_sda_new={bus_sda_new}")

                bus_sda = bus_sda_new
            else:
                bus_sda = 1  # idle bus level, nothing driving it

            scl_prev = bu_scl  # becomes TC's input for next round

            if sys_state in (3, 4) and last_sys_state == sys_state and total_rounds > 1:
                # Give a couple of extra rounds after reaching terminal state to flush
                # any last effects, then stop.
                for _ in range(3):
                    bu.step(args.bulk_cycles, 0, 0, 0, bus_sda)
                break

        else:
            print(f"WARNING: hit max-rounds ({args.max_rounds}) without reaching a terminal state")

    finally:
        bu.quit()
        tc.quit()

    print()
    print(f"Final sys_state: {last_sys_state} ({SYS_STATE_NAMES.get(last_sys_state, '?')})")
    print(f"Total rounds: {total_rounds}")


if __name__ == "__main__":
    main()