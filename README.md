## Required tools
for VHDL simulation: 
- GHDL
- GTKWave
- Git
- VS Code

recommended VS Code extensions: 
- TerosHDL
- VHDL

## Setup
### Windows
Download and install ghdl and GTKWave, then make sure the resp bin folders are added to the system `Path` environment variable. Restart VS Code/the terminal and check:
```bash
ghdl --version
gtkwave --version
```

### Linux
GHDL and GTKWave are available through the system package manager so you don't need to do any manual PATH setup. However if you downloaded them manually make sure to add the folders containing the executable to PATH e.g:
```bash
export PATH="$PATH:/path/to/ghdl/bin"
export PATH="$PATH:/path/to/gtkwave/bin"
```
 and add the lines to your shell config to make it permanent. Then restart the terminal and check with 
 ```bash
 source ~/.bashrc
 source ~/.zshrc
 ```
 or whatever shell you are using.

 ## Example VHDL test
 You can check if ghdl and gtkwave are installed and working properly with the example file in `base_unit` which implements a simple AND gate. Run these from the project root: 
 ```bash
 mkdir sim_output
 ghdl -a base_unit/src/example/and_gate.vhd
ghdl -a base_unit/tb/example/tb_and_gate.vhd
ghdl -e tb_and_gate
ghdl -r tb_and_gate --vcd=sim_output/wave.vcd
gtkwave sim_output/wave.vcd
```

In GTKWave add the signals `a`, `b`, `y` to the waveform view. The output `y` should be `1` when both `a` and `b` are `1`.