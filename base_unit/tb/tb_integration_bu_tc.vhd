library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Integration testbench: base_unit_top <-> tool_controller_top over real I2C
--
-- Drives a UART START command into base_unit_top (Start Sequence 3), the
-- same way a Robot Controller would. base_unit_top then pings EEPROM at
-- seq_id=3 and issues real I2C write transactions to tool_controller_top
--
-- Requires: ghdl -a --std=08 ...   (tool_controller_top uses real_vector)
--
-- EEPROM content expected at seq_id=3 (see eeprom_controller.vhd):
--   addr 3: MOTOR_SET_SPEED motor 0, speed 5   -> 0x1005
--   addr 4: DOUT_SET bitmask 0x01               -> 0x2001
--   addr 5: MOTOR_STOP motor 1                  -> 0x1103
--   addr 6: 0x0000 (terminator)

entity tb_integration_bu_tc is
end entity tb_integration_bu_tc;

architecture sim of tb_integration_bu_tc is

    constant CLOCK_FREQ_HZ : integer := 50_000_000;
    constant BAUD_RATE     : integer := 115_200;

    constant CLK_PERIOD : time := 20 ns;                  -- 50 MHz
    constant BIT_PERIOD  : time := 1 sec / BAUD_RATE;      -- ~8.68 us

    -- Shared clock / reset
    signal clk_i    : std_logic := '0';
    signal rst_i    : std_logic := '1';    -- active-high, drives BU directly

    -- UART (Robot Controller <-> Base Unit)
    signal uart_rx_i         : std_logic := '1';
    signal uart_tx_o         : std_logic;
    signal uart_tx_en_o      : std_logic;
    signal uart_rx_busy_o    : std_logic;
    signal uart_tx_busy_o    : std_logic;
    signal uart_framing_err_o: std_logic;

    signal sys_state_o       : std_logic_vector(7 downto 0);
    signal active_seq_o      : std_logic_vector(7 downto 0);
    signal error_code_o      : std_logic_vector(7 downto 0);
    signal tool_flags_o      : std_logic_vector(7 downto 0);

    -- I2C bus between BU (master) and TC (slave)
    signal i2c_scl_s        : std_logic;
    signal bu_sda_drive_s   : std_logic;
    signal tc_sda_drive_s   : std_logic;
    signal i2c_sda_bus_s    : std_logic;

    -- Tool Controller physical IO
    signal dig_in_s     : std_logic_vector(7 downto 0) := (others => '0');
    signal dig_out_s    : std_logic_vector(7 downto 0);
    signal analog_in_s  : real_vector(3 downto 0) := (others => 0.0);
    signal pwm1_a_s, pwm1_b_s, pwm1_c_s : std_logic;
    signal pwm2_a_s, pwm2_b_s, pwm2_c_s : std_logic;

    --------------------------------------------------------------------
    -- UART byte sender helper (8N1 format) - same as tb_base_unit_top.vhd
    --------------------------------------------------------------------
    procedure send_uart_byte(
        signal uart_line : out std_logic;
        data_byte        : in  std_logic_vector(7 downto 0)
    ) is
    begin
        uart_line <= '0';               -- start bit
        wait for BIT_PERIOD;
        for i in 0 to 7 loop
            uart_line <= data_byte(i);  -- LSB first
            wait for BIT_PERIOD;
        end loop;
        uart_line <= '1';               -- stop bit
        wait for BIT_PERIOD;
    end procedure;

begin

    --------------------------------------------------------------------
    -- Open-drain I2C bus: wired-AND of both drivers.
    -- Convention (per bu_i2c_tx / tc_i2c_rx comments): '0' pulls SDA low,
    -- '1' releases it. Bus is high only if BOTH sides release.
    --------------------------------------------------------------------
    i2c_sda_bus_s <= bu_sda_drive_s and tc_sda_drive_s;

    --------------------------------------------------------------------
    -- DUT: Base Unit
    --------------------------------------------------------------------
    dut_bu : entity work.base_unit_top
        generic map (
            CLOCK_FREQ_HZ => CLOCK_FREQ_HZ,
            BAUD_RATE     => BAUD_RATE
        )
        port map (
            clk_i              => clk_i,
            rst_i              => rst_i,
            uart_rx_i          => uart_rx_i,
            uart_tx_o          => uart_tx_o,
            uart_tx_en_o       => uart_tx_en_o,
            uart_rx_busy_o     => uart_rx_busy_o,
            uart_tx_busy_o     => uart_tx_busy_o,
            uart_framing_err_o => uart_framing_err_o,
            sys_state_o        => sys_state_o,
            active_seq_o       => active_seq_o,
            error_code_o       => error_code_o,
            tool_flags_o       => tool_flags_o,
            i2c_scl_o          => i2c_scl_s,
            i2c_sda_i          => i2c_sda_bus_s,
            i2c_sda_drive_o    => bu_sda_drive_s
        );

    --------------------------------------------------------------------
    -- DUT: Tool Controller
    --------------------------------------------------------------------
    dut_tc : entity work.tool_controller_top
        generic map (
            I2C_ADDRESS => "1000010"   -- 0x42, must match BU's TC_I2C_ADDRESS
        )
        port map (
            clk_i           => clk_i,
            rst_n_i         => not rst_i,   -- TC uses active-low reset
            i2c_scl_i       => i2c_scl_s,
            i2c_sda_i       => i2c_sda_bus_s,
            i2c_sda_drive_o => tc_sda_drive_s,
            dig_in_i        => dig_in_s,
            dig_out_o       => dig_out_s,
            analog_in_i     => analog_in_s,
            pwm1_a_o        => pwm1_a_s,
            pwm1_b_o        => pwm1_b_s,
            pwm1_c_o        => pwm1_c_s,
            pwm2_a_o        => pwm2_a_s,
            pwm2_b_o        => pwm2_b_s,
            pwm2_c_o        => pwm2_c_s
        );

    --------------------------------------------------------------------
    -- Clock: 50 MHz, shared by both DUTs (design has no CDC between them)
    --------------------------------------------------------------------
    clk_process : process
    begin
        while true loop
            clk_i <= '0';
            wait for CLK_PERIOD / 2;
            clk_i <= '1';
            wait for CLK_PERIOD / 2;
        end loop;
    end process;

    --------------------------------------------------------------------
    -- Stimulus
    --------------------------------------------------------------------
    stimulus : process
    begin

        rst_i <= '1';
        wait for 100 ns;
        rst_i <= '0';
        wait for 1 us;

        ----------------------------------------------------------------
        -- Scenario A (normal path): START command, sequence 3
        -- Frame: AA 02 01 03 CA  (CRC verified: crc8(02,01,03) = 0xCA)
        ----------------------------------------------------------------
        report "Sending START (seq_id=3) over UART";
        send_uart_byte(uart_rx_i, x"AA");
        send_uart_byte(uart_rx_i, x"02");
        send_uart_byte(uart_rx_i, x"01");
        send_uart_byte(uart_rx_i, x"03");
        send_uart_byte(uart_rx_i, x"CA");

        report "UART frame sent, sys_state=" & integer'image(to_integer(unsigned(sys_state_o)));

        -- Give the 3-instruction I2C sequence time to fully complete.
        -- Worst-case estimate ~1.7 ms of I2C bus time at CLK_DIV=250 (100 kHz
        -- I2C), plus UART send time; 5 ms gives comfortable margin.
        wait for 5 ms;

        ----------------------------------------------------------------
        -- Checks
        ----------------------------------------------------------------
        report "Final sys_state=" & integer'image(to_integer(unsigned(sys_state_o))) &
               " active_seq="     & integer'image(to_integer(unsigned(active_seq_o))) &
               " error_code="     & integer'image(to_integer(unsigned(error_code_o)));

        assert sys_state_o = x"03"
            report "FAIL: expected sys_state=0x03 (Finished) after sequence completion, got " &
                   integer'image(to_integer(unsigned(sys_state_o)))
            severity error;

        assert error_code_o = x"00"
            report "FAIL: expected error_code=0x00, got " &
                   integer'image(to_integer(unsigned(error_code_o)))
            severity error;

        -- DOUT_SET (0x2001) should have set the Tool Controller's digital
        -- outputs to bitmask 0x01 and the following MOTOR_STOP (0x1103)
        -- does not touch dig_out, so it should still read 0x01 here.
        assert dig_out_s = x"01"
            report "FAIL: expected dig_out_s=0x01, got 0x" &
                   to_hstring(unsigned(dig_out_s))
            severity error;

        if sys_state_o = x"03" and error_code_o = x"00" and dig_out_s = x"01" then
            report "ALL INTEGRATION CHECKS PASSED (Scenario A: normal sequence)" severity note;
        end if;

        -- NOTE: pwm1_*/pwm2_* are not asserted here — tc_io_block.vhd
        -- (which generates the actual BLDC commutation waveform from
        -- reg_m0_speed) hasn't been shared yet, so I don't know the
        -- exact expected waveform to check against. Inspect these
        -- signals in GTKWave for now; share tc_io_block.vhd and I can
        -- add a precise assertion here too.

        ----------------------------------------------------------------
        -- Scenario B (fault path): START with seq_id=10, which is never
        -- programmed in eeprom_controller (defaults to x"0000"). This is
        -- the very first fetch of the sequence, so bu_sequence_controller
        -- should report Invalid Sequence ID rather than silently
        -- "succeeding" at doing nothing.
        -- Frame: AA 02 01 0A F5  (CRC verified: crc8(02,01,0A) = 0xF5)
        ----------------------------------------------------------------
        report "Sending START (seq_id=10, unprogrammed) over UART";
        send_uart_byte(uart_rx_i, x"AA");
        send_uart_byte(uart_rx_i, x"02");
        send_uart_byte(uart_rx_i, x"01");
        send_uart_byte(uart_rx_i, x"0A");
        send_uart_byte(uart_rx_i, x"F5");

        -- This should resolve almost immediately (a single EEPROM fetch,
        -- no I2C transaction at all), but give it the same margin anyway.
        wait for 1 ms;

        report "Fault-path sys_state=" & integer'image(to_integer(unsigned(sys_state_o))) &
               " error_code="          & integer'image(to_integer(unsigned(error_code_o)));

        assert sys_state_o = x"04"
            report "FAIL: expected sys_state=0x04 (Error) for unprogrammed seq_id, got " &
                   integer'image(to_integer(unsigned(sys_state_o)))
            severity error;

        assert error_code_o = x"02"
            report "FAIL: expected error_code=0x02 (Invalid Sequence ID), got " &
                   integer'image(to_integer(unsigned(error_code_o)))
            severity error;

        if sys_state_o = x"04" and error_code_o = x"02" then
            report "ALL INTEGRATION CHECKS PASSED (Scenario B: invalid sequence ID)" severity note;
        end if;

        report "Simulation finished.";
        wait;

    end process stimulus;

end architecture sim;