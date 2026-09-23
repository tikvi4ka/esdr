library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- ============================================================================
-- Integration testbench: Scenario C - full IO coverage demo
--
-- Same DUT/bus-coupling pattern as tb_integration_bu_tc.vhd, but exercises
-- BOTH motors, all 8 digital outputs, all 8 digital inputs (via DIN_READ),
-- and all 4 ADC channels (via ADC_READ) - the sequence programmed at
-- seq_id=20 in eeprom_controller.vhd.
--
-- Requires: ghdl -a --std=08 ...  (tool_controller_top uses real_vector)
--
-- dig_in_s and analog_in_s are driven with fixed, deliberately
-- non-trivial "simulated sensor" values BEFORE the sequence starts, so
-- DIN_READ/ADC_READ actually return something meaningful to check.
-- ============================================================================

entity tb_integration_scenario_c is
end entity tb_integration_scenario_c;

architecture sim of tb_integration_scenario_c is

    constant CLOCK_FREQ_HZ : integer := 50_000_000;
    constant BAUD_RATE     : integer := 115_200;

    constant CLK_PERIOD : time := 20 ns;
    constant BIT_PERIOD  : time := 1 sec / BAUD_RATE;

    signal clk_i    : std_logic := '0';
    signal rst_i    : std_logic := '1';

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

    signal read_data_o       : std_logic_vector(7 downto 0);
    signal read_valid_o      : std_logic;

    signal i2c_scl_s        : std_logic;
    signal bu_sda_drive_s   : std_logic;
    signal tc_sda_drive_s   : std_logic;
    signal i2c_sda_bus_s    : std_logic;

    -- Tool Controller physical IO - the "simulated sensors" being probed
    signal dig_in_s     : std_logic_vector(7 downto 0) := x"55";  -- 01010101
    signal dig_out_s    : std_logic_vector(7 downto 0);
    signal analog_in_s  : real_vector(3 downto 0) := (0 => 5.0, 1 => -5.0, 2 => 10.0, 3 => -2.5);
    signal pwm1_a_s, pwm1_b_s, pwm1_c_s : std_logic;
    signal pwm2_a_s, pwm2_b_s, pwm2_c_s : std_logic;

    -- Capture buffer for the 5 expected read-backs: DIN_READ, ADC ch0..3
    type read_capture_t is array (0 to 4) of std_logic_vector(7 downto 0);
    signal read_capture_s     : read_capture_t;
    signal read_capture_idx_s : integer := 0;

    procedure send_uart_byte(
        signal uart_line : out std_logic;
        data_byte        : in  std_logic_vector(7 downto 0)
    ) is
    begin
        uart_line <= '0';
        wait for BIT_PERIOD;
        for i in 0 to 7 loop
            uart_line <= data_byte(i);
            wait for BIT_PERIOD;
        end loop;
        uart_line <= '1';
        wait for BIT_PERIOD;
    end procedure;

begin

    i2c_sda_bus_s <= bu_sda_drive_s and tc_sda_drive_s;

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
            read_data_o        => read_data_o,
            read_valid_o       => read_valid_o,
            i2c_scl_o          => i2c_scl_s,
            i2c_sda_i          => i2c_sda_bus_s,
            i2c_sda_drive_o    => bu_sda_drive_s
        );

    dut_tc : entity work.tool_controller_top
        generic map (
            I2C_ADDRESS => "1000010"
        )
        port map (
            clk_i           => clk_i,
            rst_n_i         => not rst_i,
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

    clk_process : process
    begin
        while true loop
            clk_i <= '0';
            wait for CLK_PERIOD / 2;
            clk_i <= '1';
            wait for CLK_PERIOD / 2;
        end loop;
    end process;

    -- Captures each successful read-back as it happens - order matches
    -- the sequence: DIN_READ, ADC ch0, ch1, ch2, ch3.
    capture_p : process(clk_i)
    begin
        if rising_edge(clk_i) then
            if read_valid_o = '1' and read_capture_idx_s <= 4 then
                read_capture_s(read_capture_idx_s) <= read_data_o;
                read_capture_idx_s <= read_capture_idx_s + 1;
            end if;
        end if;
    end process capture_p;

    stimulus : process
    begin

        rst_i <= '1';
        wait for 100 ns;
        rst_i <= '0';
        wait for 1 us;

        ----------------------------------------------------------------
        -- Scenario C: START, sequence 20
        -- Frame: AA 02 01 14 <CRC>  (seq_id 20 = 0x14)
        ----------------------------------------------------------------
        report "Sending START (seq_id=20) over UART";
        send_uart_byte(uart_rx_i, x"AA");
        send_uart_byte(uart_rx_i, x"02");
        send_uart_byte(uart_rx_i, x"01");
        send_uart_byte(uart_rx_i, x"14");
        send_uart_byte(uart_rx_i, x"AF");  -- crc8(02,01,14), verified

        -- 9 instructions, 5 with a read-back attached (~8ms estimated),
        -- generous margin.
        wait for 20 ms;

        report "Final sys_state=" & integer'image(to_integer(unsigned(sys_state_o))) &
               " error_code=" & integer'image(to_integer(unsigned(error_code_o))) &
               " dig_out=0x" & to_hstring(unsigned(dig_out_s));

        assert sys_state_o = x"03"
            report "FAIL: expected sys_state=0x03 (Finished), got " &
                   integer'image(to_integer(unsigned(sys_state_o)))
            severity error;

        assert error_code_o = x"00"
            report "FAIL: expected error_code=0x00, got " &
                   integer'image(to_integer(unsigned(error_code_o)))
            severity error;

        assert dig_out_s = x"CC"
            report "FAIL: expected dig_out_s=0xCC, got 0x" & to_hstring(unsigned(dig_out_s))
            severity error;

        assert read_capture_idx_s = 5
            report "FAIL: expected 5 read-backs captured, got " &
                   integer'image(read_capture_idx_s)
            severity error;

        -- DIN_READ should return dig_in_s directly (0x55)
        assert read_capture_s(0) = x"55"
            report "FAIL: DIN_READ expected 0x55, got 0x" & to_hstring(unsigned(read_capture_s(0)))
            severity error;

        -- ADC ch0 = 5.0V  -> 5.0*12.8=64  -> 0x40
        assert read_capture_s(1) = x"40"
            report "FAIL: ADC ch0 expected 0x40, got 0x" & to_hstring(unsigned(read_capture_s(1)))
            severity error;

        -- ADC ch1 = -5.0V -> -64 (two's complement) -> 0xC0
        assert read_capture_s(2) = x"C0"
            report "FAIL: ADC ch1 expected 0xC0, got 0x" & to_hstring(unsigned(read_capture_s(2)))
            severity error;

        -- ADC ch2 = 10.0V -> 128, saturates to 127 -> 0x7F
        assert read_capture_s(3) = x"7F"
            report "FAIL: ADC ch2 expected 0x7F, got 0x" & to_hstring(unsigned(read_capture_s(3)))
            severity error;

        -- ADC ch3 = -2.5V -> -32 (two's complement) -> 0xE0
        assert read_capture_s(4) = x"E0"
            report "FAIL: ADC ch3 expected 0xE0, got 0x" & to_hstring(unsigned(read_capture_s(4)))
            severity error;

        if sys_state_o = x"03" and error_code_o = x"00" and dig_out_s = x"CC"
           and read_capture_idx_s = 5
           and read_capture_s(0) = x"55" and read_capture_s(1) = x"40"
           and read_capture_s(2) = x"C0" and read_capture_s(3) = x"7F"
           and read_capture_s(4) = x"E0"
        then
            report "ALL INTEGRATION CHECKS PASSED (Scenario C: full IO coverage)" severity note;
        end if;

        report "Simulation finished.";
        wait;

    end process stimulus;

end architecture sim;