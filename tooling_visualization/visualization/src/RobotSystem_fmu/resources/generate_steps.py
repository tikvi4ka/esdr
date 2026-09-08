#!/usr/bin/env python3
"""
Generates STEP lines matching exactly what RobotSystem_fmi.c sent in the
stuck run: 50000-cycle chunks, trigger=1 on the first line only, then 0.
Feed this into ghdl -r directly (bypassing the DLL entirely) to test
whether chunking itself causes the stall, with a waveform enabled for
inspection.

Usage:
    python generate_steps.py 10 > steps.txt
    ghdl -r --std=08 cosim_robot_system --ieee-asserts=disable --wave=chunked.ghw < steps.txt
"""
import sys

n_calls = int(sys.argv[1]) if len(sys.argv) > 1 else 10

for i in range(n_calls):
    trigger = 1  # held constant, matching what the GUI/DLL actually sent every call
    print(f"STEP 50000 {trigger} 1 3 0 0.0 0.0 0.0 0.0")
print("QUIT")