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

## BU/TC I2C link test

`tb_bu_tc_i2c_link` connects the Base Unit controller transmitter and receiver
to the matching Tool Controller targets through open-drain SDA buses. It checks
both a four-byte BU-to-TC write and a two-byte TC-to-BU read.

Run it from the project root:

```bash
mkdir -p sim_output
ghdl -a --std=08 base_unit/src/bu_i2c_tx.vhd
ghdl -a --std=08 base_unit/src/bu_i2c_rx.vhd
ghdl -a --std=08 tool_controller/src/tc_i2c_rx.vhd
ghdl -a --std=08 tool_controller/src/tc_i2c_tx.vhd
ghdl -a --std=08 base_unit/tb/tb_bu_tc_i2c_link.vhd
ghdl -e --std=08 tb_bu_tc_i2c_link
ghdl -r --std=08 tb_bu_tc_i2c_link --vcd=sim_output/bu_tc_i2c_link.vcd
```

The simulation ends with `PASS: BU <-> TC I2C link works in both directions`.

## Tool Controller

Run these from the project root.

### ADC test

```bash
ghdl -a --std=08 tool_controller/src/ADC_8_bit.vhd
ghdl -a --std=08 tool_controller/tb/tb_ADC_8_bit.vhd
ghdl -e --std=08 tb_ADC_8_bit
ghdl -r --std=08 tb_ADC_8_bit
```

### Frame decoder test

```bash
ghdl -a --std=08 tool_controller/src/tc_frame_decoder.vhd
ghdl -a --std=08 tool_controller/tb/tb_tc_frame_decoder.vhd
ghdl -e --std=08 tb_tc_frame_decoder
ghdl -r --std=08 tb_tc_frame_decoder
```

### Command executor test

```bash
ghdl -a --std=08 tool_controller/src/tc_command_executor.vhd
ghdl -a --std=08 tool_controller/tb/tb_tc_cmd_executor.vhd
ghdl -e --std=08 tb_tc_cmd_executor
ghdl -r --std=08 tb_tc_cmd_executor
```

### IO block test

```bash
ghdl -a --std=08 tool_controller/src/ADC_8_bit.vhd
ghdl -a --std=08 tool_controller/src/tc_bdcm_driver.vhd
ghdl -a --std=08 tool_controller/src/tc_io_block.vhd
ghdl -a --std=08 tool_controller/tb/tb_tc_io_block.vhd
ghdl -e --std=08 tb_tc_io_block
ghdl -r --std=08 tb_tc_io_block
```

### BLDC driver test

```bash
ghdl -a --std=08 tool_controller/src/tc_bdcm_driver.vhd
ghdl -a --std=08 tool_controller/tb/tb_tc_bldc_driver.vhd
ghdl -e --std=08 tb_tc_bldc_driver
ghdl -r --std=08 tb_tc_bldc_driver
```

### Response encoder test

```bash
ghdl -a --std=08 base_unit/src/bu_i2c_tx.vhd
ghdl -a --std=08 tool_controller/src/tc_response_encoder.vhd
ghdl -a --std=08 tool_controller/tb/tb_tc_response_encoder.vhd
ghdl -e --std=08 tb_tc_response_encoder
ghdl -r --std=08 tb_tc_response_encoder
```

### Tool Controller top-level test

```bash
ghdl -a --std=08 base_unit/src/bu_i2c_tx.vhd
ghdl -a --std=08 tool_controller/src/ADC_8_bit.vhd
ghdl -a --std=08 tool_controller/src/tc_bdcm_driver.vhd
ghdl -a --std=08 tool_controller/src/tc_i2c_rx.vhd
ghdl -a --std=08 tool_controller/src/tc_i2c_tx.vhd
ghdl -a --std=08 tool_controller/src/tc_frame_decoder.vhd
ghdl -a --std=08 tool_controller/src/tc_command_executor.vhd
ghdl -a --std=08 tool_controller/src/tc_io_block.vhd
ghdl -a --std=08 tool_controller/src/tc_response_encoder.vhd
ghdl -a --std=08 tool_controller/src/tool_controller_top.vhd
ghdl -a --std=08 tool_controller/tb/tb_tool_controller_top.vhd
ghdl -e --std=08 tb_tool_controller_top
ghdl -r --std=08 tb_tool_controller_top
```

## Base Unit/Tool Controller Integration

Run this from the project root.

```bash
ghdl -a --std=08 base_unit/src/eeprom_pkg.vhd
ghdl -a --std=08 base_unit/src/bu_i2c_tx.vhd
ghdl -a --std=08 base_unit/src/bu_i2c_rx.vhd
ghdl -a --std=08 base_unit/src/uart_tx.vhd
ghdl -a --std=08 base_unit/src/uart_rx.vhd
ghdl -a --std=08 base_unit/src/bu_frame_encoder.vhd
ghdl -a --std=08 base_unit/src/bu_frame_encoder.vhd
ghdl -a --std=08 base_unit/src/bu_frame_encoder.vhd
ghdl -a --std=08 tool_controller/src/tc_response_encoder.vhd
ghdl -a --std=08 tool_controller/src/tc_i2c_tx.vhd
ghdl -a --std=08 tool_controller/src/tc_i2c_rx.vhd
ghdl -a --std=08 base_unit/src/eeprom_controller.vhd
ghdl -a --std=08 base_unit/src/bu_sequence_controller.vhd
ghdl -a --std=08 base_unit/src/bu_input_decoder.vhd
ghdl -a --std=08 base_unit/src/bu_input_frontend.vhd
ghdl -a --std=08 base_unit/src/bu_output_frontend.vhd
ghdl -a --std=08 base_unit/src/base_unit_top.vhd
ghdl -a --std=08 tool_controller/src/adc_8_bit.vhd
ghdl -a --std=08 tool_controller/src/tc_bdcm_driver.vhd
ghdl -a --std=08 tool_controller/src/tc_io_block.vhd
ghdl -a --std=08 tool_controller/src/tc_frame_decoder.vhd
ghdl -a --std=08 tool_controller/src/tc_command_executor.vhd
ghdl -a --std=08 base_unit/src/base_unit_top.vhd
ghdl -a --std=08 tool_controller/src/tool_controller_top.vhd
ghdl -a --std=08 base_unit/tb/tb_integration_bu_tc.vhd
ghdl -e --std=08 tb_integration_bu_tc
ghdl -r --std=08 tb_integration_bu_tc --wave=integration.ghw
gtkwave integration.ghw
```