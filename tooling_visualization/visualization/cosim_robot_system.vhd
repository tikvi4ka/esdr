library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

-- ============================================================================
-- Combined co-simulation driver: Base Unit + Tool Controller + I2C bus
--
-- Wraps base_unit_top AND tool_controller_top UNTOUCHED, in the SAME GHDL
-- simulation - identical topology to tb_integration_bu_tc.vhd (shared
-- clock, internal open-drain wired-AND bus), but driven by an external
-- STEP/RESULT protocol instead of a fixed testbench script.
--
-- Because BU<->TC communication is entirely internal VHDL signal exchange
-- (not crossing any external boundary), the external protocol can be
-- stepped as coarsely as the host wants - the internal loop always
-- advances at true 20ns cycle resolution regardless of how large n_cycles
-- is per call. This is what makes it safe to drive from twin's 1ms tick:
-- one STEP call with n_cycles=50000 correctly runs the ENTIRE internal
-- BU<->TC exchange at full fidelity, then reports the physical boundary
-- state at the end.
--
-- External protocol operates ONLY at the physical/decoded boundary -
-- I2C never appears here at all:
--
--   STEP <n_cycles> <trigger:0/1> <cmd_type> <seq_id> <dig_in:0-255> <adc0> <adc1> <adc2> <adc3>
--   -> RESULT <sys_state> <active_seq> <error_code> <tool_flags> <dig_out>
--             <pwm1_a> <pwm1_b> <pwm1_c> <pwm2_a> <pwm2_b> <pwm2_c>
--             <motor0_speed> <motor1_speed> <read_data> <read_valid>
--   QUIT
--
-- cmd_type values (match Robot Controller Interface Specification):
--   1=START (seq_id used as payload)  2=STOP  3=PAUSE  4=RESUME
--   16=STATUS_REQ  32=RESET_ERROR  0=no command this call
-- ============================================================================

entity cosim_robot_system is
end entity cosim_robot_system;

architecture cosim of cosim_robot_system is

    constant CLOCK_FREQ_HZ : integer := 50_000_000;
    constant BAUD_RATE     : integer := 115_200;
    constant CLK_PERIOD    : time    := 1 sec / CLOCK_FREQ_HZ;
    constant CLKS_PER_BIT  : integer := CLOCK_FREQ_HZ / BAUD_RATE;

    constant C_CMD_START       : std_logic_vector(7 downto 0) := x"01";
    constant C_CMD_STOP        : std_logic_vector(7 downto 0) := x"02";
    constant C_CMD_PAUSE       : std_logic_vector(7 downto 0) := x"03";
    constant C_CMD_RESUME      : std_logic_vector(7 downto 0) := x"04";
    constant C_CMD_STATUS_REQ  : std_logic_vector(7 downto 0) := x"10";
    constant C_CMD_RESET_ERROR : std_logic_vector(7 downto 0) := x"20";

    type frame_bytes_t is array (0 to 4) of std_logic_vector(7 downto 0);

    -- Shared clock / reset (both DUTs on the SAME clock - no CDC in this design)
    signal clk_i : std_logic := '0';
    signal rst_i : std_logic := '1';

    -- Base Unit <-> "Robot Controller" (internal UART, driven by the sender FSM below)
    signal uart_rx_i          : std_logic := '1';
    signal uart_tx_o          : std_logic;
    signal uart_tx_en_o       : std_logic;
    signal uart_rx_busy_o     : std_logic;
    signal uart_tx_busy_o     : std_logic;
    signal uart_framing_err_o : std_logic;

    signal sys_state_o  : std_logic_vector(7 downto 0);
    signal active_seq_o : std_logic_vector(7 downto 0);
    signal error_code_o : std_logic_vector(7 downto 0);
    signal tool_flags_o : std_logic_vector(7 downto 0);
    signal read_data_s  : std_logic_vector(7 downto 0);
    signal read_valid_s : std_logic;

    -- Internal I2C bus between BU and TC - never exposed externally
    signal i2c_scl_s      : std_logic;
    signal bu_sda_drive_s : std_logic;
    signal tc_sda_drive_s : std_logic;
    signal i2c_sda_bus_s  : std_logic;

    -- Tool Controller physical IO - the actual FMU boundary on this side
    signal dig_in_s    : std_logic_vector(7 downto 0) := (others => '0');
    signal dig_out_s   : std_logic_vector(7 downto 0);
    signal analog_in_s : real_vector(3 downto 0) := (others => 0.0);
    signal pwm1_a_s, pwm1_b_s, pwm1_c_s : std_logic;
    signal pwm2_a_s, pwm2_b_s, pwm2_c_s : std_logic;
    signal motor0_speed_s, motor1_speed_s : std_logic_vector(7 downto 0);

    -- Internal UART sender FSM (identical to cosim_base_unit.vhd)
    type uart_state_t is (S_IDLE, S_START_BIT, S_DATA_BITS, S_STOP_BIT);
    signal uart_state_s   : uart_state_t := S_IDLE;
    signal bit_timer_s    : integer range 0 to CLKS_PER_BIT - 1 := 0;
    signal bit_idx_s      : integer range 0 to 7 := 0;
    signal byte_idx_s     : integer range 0 to 4 := 0;
    signal frame_s        : frame_bytes_t := (others => (others => '0'));
    signal frame_len_s    : integer range 0 to 5 := 0;
    signal shift_s        : std_logic_vector(7 downto 0) := (others => '0');

    signal start_send_s   : std_logic := '0';
    signal cmd_type_reg_s : std_logic_vector(7 downto 0) := (others => '0');
    signal seq_id_reg_s   : std_logic_vector(7 downto 0) := (others => '0');

    -- CRC-8: polynomial 0x07, init 0x00 (identical to bu_frame_encoder etc.)
    function crc8_update (
        crc_in  : std_logic_vector(7 downto 0);
        data_in : std_logic_vector(7 downto 0)
    ) return std_logic_vector is
        variable crc_v : unsigned(7 downto 0);
    begin
        crc_v := unsigned(crc_in xor data_in);
        for i in 0 to 7 loop
            if crc_v(7) = '1' then
                crc_v := (crc_v(6 downto 0) & '0') xor to_unsigned(7, 8);
            else
                crc_v := crc_v(6 downto 0) & '0';
            end if;
        end loop;
        return std_logic_vector(crc_v);
    end function;

    function to_sl(v : integer) return std_logic is
    begin
        if v = 0 then
            return '0';
        else
            return '1';
        end if;
    end function;

    function to_int(v : std_logic) return integer is
    begin
        if v = '1' then
            return 1;
        else
            return 0;
        end if;
    end function;

begin

    --------------------------------------------------------------------
    -- DUT: Base Unit, untouched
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
            read_data_o        => read_data_s,
            read_valid_o       => read_valid_s,
            i2c_scl_o          => i2c_scl_s,
            i2c_sda_i          => i2c_sda_bus_s,
            i2c_sda_drive_o    => bu_sda_drive_s
        );

    --------------------------------------------------------------------
    -- DUT: Tool Controller, untouched
    --------------------------------------------------------------------
    dut_tc : entity work.tool_controller_top
        generic map (
            I2C_ADDRESS => "1000010"   -- 0x42, must match TC_I2C_ADDRESS in bu_sequence_controller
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
            pwm2_c_o        => pwm2_c_s,
            motor0_speed_o  => motor0_speed_s,
            motor1_speed_o  => motor1_speed_s
        );

    --------------------------------------------------------------------
    -- Internal open-drain I2C bus: wired-AND of both drivers. This is
    -- ordinary VHDL signal logic, resolved within the same simulation -
    -- no external stepping granularity applies to it at all.
    --------------------------------------------------------------------
    i2c_sda_bus_s <= bu_sda_drive_s and tc_sda_drive_s;

    --------------------------------------------------------------------
    -- uart_rx_i combinational output
    --------------------------------------------------------------------
    uart_line_p : process(uart_state_s, shift_s, bit_idx_s)
    begin
        uart_rx_i <= '1';  -- idle / stop bit level
        case uart_state_s is
            when S_START_BIT => uart_rx_i <= '0';
            when S_DATA_BITS => uart_rx_i <= shift_s(bit_idx_s);
            when others      => null;
        end case;
    end process uart_line_p;

    --------------------------------------------------------------------
    -- UART sender FSM: builds a frame from cmd_type_reg_s/seq_id_reg_s on
    -- start_send_s, then bit-bangs it out at real UART timing.
    --------------------------------------------------------------------
    uart_send_p : process(clk_i)
        variable frame_v : frame_bytes_t;
        variable len_v   : integer range 0 to 5;
        variable crc_v   : std_logic_vector(7 downto 0);
    begin
        if rising_edge(clk_i) then
            if rst_i = '1' then
                uart_state_s <= S_IDLE;
                bit_timer_s  <= 0;
                bit_idx_s    <= 0;
                byte_idx_s   <= 0;
                frame_len_s  <= 0;

            elsif uart_state_s = S_IDLE then
                if start_send_s = '1' then
                    frame_v := (others => (others => '0'));
                    case cmd_type_reg_s is
                        when C_CMD_START =>
                            crc_v      := crc8_update(x"00", x"02");
                            crc_v      := crc8_update(crc_v, C_CMD_START);
                            crc_v      := crc8_update(crc_v, seq_id_reg_s);
                            frame_v(0) := x"AA";
                            frame_v(1) := x"02";
                            frame_v(2) := C_CMD_START;
                            frame_v(3) := seq_id_reg_s;
                            frame_v(4) := crc_v;
                            len_v      := 5;

                        when C_CMD_STOP | C_CMD_PAUSE | C_CMD_RESUME |
                             C_CMD_STATUS_REQ | C_CMD_RESET_ERROR =>
                            crc_v      := crc8_update(x"00", x"01");
                            crc_v      := crc8_update(crc_v, cmd_type_reg_s);
                            frame_v(0) := x"AA";
                            frame_v(1) := x"01";
                            frame_v(2) := cmd_type_reg_s;
                            frame_v(3) := crc_v;
                            len_v      := 4;

                        when others =>
                            len_v := 0;  -- unrecognized / no command
                    end case;

                    if len_v > 0 then
                        frame_s      <= frame_v;
                        frame_len_s  <= len_v;
                        shift_s      <= frame_v(0);
                        byte_idx_s   <= 0;
                        bit_idx_s    <= 0;
                        bit_timer_s  <= 0;
                        uart_state_s <= S_START_BIT;
                    end if;
                end if;

            else
                if bit_timer_s = CLKS_PER_BIT - 1 then
                    bit_timer_s <= 0;

                    case uart_state_s is
                        when S_START_BIT =>
                            bit_idx_s    <= 0;
                            uart_state_s <= S_DATA_BITS;

                        when S_DATA_BITS =>
                            if bit_idx_s = 7 then
                                uart_state_s <= S_STOP_BIT;
                            else
                                bit_idx_s <= bit_idx_s + 1;
                            end if;

                        when S_STOP_BIT =>
                            if byte_idx_s = frame_len_s - 1 then
                                uart_state_s <= S_IDLE;
                            else
                                byte_idx_s   <= byte_idx_s + 1;
                                shift_s      <= frame_s(byte_idx_s + 1);
                                bit_idx_s    <= 0;
                                uart_state_s <= S_START_BIT;
                            end if;

                        when others =>
                            null;
                    end case;
                else
                    bit_timer_s <= bit_timer_s + 1;
                end if;
            end if;
        end if;
    end process uart_send_p;

    --------------------------------------------------------------------
    -- STEP protocol driver. n_cycles can be arbitrarily large (e.g.
    -- 50000, matching a 1ms external tick at 20ns/cycle) - the internal
    -- loop below always advances one true 20ns clk_i edge at a time,
    -- so BU<->TC<->bus exchange is always at full fidelity regardless
    -- of how coarsely the EXTERNAL host calls this driver.
    --------------------------------------------------------------------
    driver_p : process
        variable line_in, line_out : line;
        variable cmd_v       : string(1 to 4);
        variable n_cycles_v  : integer;
        variable trigger_v   : integer;
        variable prev_trigger_v : integer := 0;  -- for rising-edge detection
        variable cmd_type_v  : integer;
        variable seq_id_v    : integer;
        variable dig_in_v    : integer;
        variable adc0_v, adc1_v, adc2_v, adc3_v : real;
        variable trigger_edge_v : integer;

        -- Machining-cycle auto-chain: seq_id=30 (roughing, main spindle)
        -- is fired externally like any other START. Once it reaches
        -- sys_state=Done, the driver waits on DIN0 (dig_in_s bit 0) - the
        -- "tool at end of travel" checkpoint sensor - before auto-firing
        -- seq_id=40 (parting-off, sub-spindle). No second external START
        -- is ever sent; only the sensor input needs to go high.
        -- chain_stage_v: 0 = idle/not armed
        --                1 = waiting on seq 30 to reach Done
        --                2 = seq 30 done, waiting on DIN0 checkpoint sensor
        --                3 = waiting on seq 40 to reach Done (then -> 0)
        variable chain_stage_v     : integer range 0 to 3 := 0;
        variable prev_sys_state_v  : integer := 0;
        variable pending_clear_v   : boolean := false;
        variable sys_state_now_v   : integer;
        variable active_seq_now_v  : integer;
    begin
        rst_i <= '1';
        wait for CLK_PERIOD * 5;
        rst_i <= '0';

        loop
            readline(input, line_in);
            read(line_in, cmd_v);

            if cmd_v = "STEP" then
                read(line_in, n_cycles_v);
                read(line_in, trigger_v);
                read(line_in, cmd_type_v);
                read(line_in, seq_id_v);
                read(line_in, dig_in_v);
                read(line_in, adc0_v);
                read(line_in, adc1_v);
                read(line_in, adc2_v);
                read(line_in, adc3_v);

                -- Only pulse on a 0->1 transition of the EXTERNAL trigger
                -- input, not simply whenever it reads '1'. A caller that
                -- holds trigger constant across many DoStep calls (e.g.
                -- a simple FMU GUI with no time-varying input support)
                -- must only cause ONE internal start pulse, not one per
                -- external call.
                if trigger_v = 1 and prev_trigger_v = 0 then
                    trigger_edge_v := 1;
                else
                    trigger_edge_v := 0;
                end if;
                prev_trigger_v := trigger_v;

                cmd_type_reg_s <= std_logic_vector(to_unsigned(cmd_type_v, 8));
                seq_id_reg_s   <= std_logic_vector(to_unsigned(seq_id_v, 8));
                start_send_s   <= to_sl(trigger_edge_v);
                dig_in_s       <= std_logic_vector(to_unsigned(dig_in_v, 8));
                analog_in_s    <= (0 => adc0_v, 1 => adc1_v, 2 => adc2_v, 3 => adc3_v);

                -- Arm the machining-cycle chain when the external caller
                -- triggers seq_id=30. Reset the Done edge-detector to the
                -- CURRENT sys_state first, so a leftover "Done" from a
                -- previous run doesn't immediately false-trigger stage 2.
                if trigger_edge_v = 1 and seq_id_v = 30 then
                    chain_stage_v    := 1;
                    prev_sys_state_v := to_integer(unsigned(sys_state_o));
                end if;

                for i in 1 to n_cycles_v loop
                    clk_i <= '0';
                    wait for CLK_PERIOD / 2;
                    clk_i <= '1';
                    wait for CLK_PERIOD / 2;
                    if i = 1 then
                        start_send_s <= '0';
                    end if;

                    if pending_clear_v then
                        start_send_s   <= '0';
                        pending_clear_v := false;
                    end if;

                    sys_state_now_v  := to_integer(unsigned(sys_state_o));
                    active_seq_now_v := to_integer(unsigned(active_seq_o));

                    if chain_stage_v = 1 and sys_state_now_v = 3
                       and prev_sys_state_v /= 3 and active_seq_now_v = 30 then
                        -- Stage 1 (roughing) just completed. Don't fire
                        -- stage 2 yet - move to waiting on the checkpoint
                        -- sensor instead.
                        chain_stage_v := 2;

                    elsif chain_stage_v = 2 and dig_in_s(0) = '1' then
                        -- Checkpoint sensor (DIN0) has gone high - the
                        -- tool is reported at end of travel. NOW fire
                        -- stage 2 (parting-off) without any external
                        -- STEP/START from the caller.
                        cmd_type_reg_s <= C_CMD_START;
                        seq_id_reg_s   <= std_logic_vector(to_unsigned(40, 8));
                        start_send_s   <= '1';
                        pending_clear_v := true;
                        chain_stage_v   := 3;

                    elsif chain_stage_v = 3 and sys_state_now_v = 3
                          and prev_sys_state_v /= 3 and active_seq_now_v = 40 then
                        -- Stage 2 (parting-off) done - chain complete.
                        chain_stage_v := 0;
                    end if;

                    prev_sys_state_v := sys_state_now_v;
                end loop;

                write(line_out, string'("RESULT "));
                write(line_out, to_integer(unsigned(sys_state_o)));
                write(line_out, string'(" "));
                write(line_out, to_integer(unsigned(active_seq_o)));
                write(line_out, string'(" "));
                write(line_out, to_integer(unsigned(error_code_o)));
                write(line_out, string'(" "));
                write(line_out, to_integer(unsigned(tool_flags_o)));
                write(line_out, string'(" "));
                write(line_out, to_integer(unsigned(dig_out_s)));
                write(line_out, string'(" "));
                write(line_out, to_int(pwm1_a_s));
                write(line_out, string'(" "));
                write(line_out, to_int(pwm1_b_s));
                write(line_out, string'(" "));
                write(line_out, to_int(pwm1_c_s));
                write(line_out, string'(" "));
                write(line_out, to_int(pwm2_a_s));
                write(line_out, string'(" "));
                write(line_out, to_int(pwm2_b_s));
                write(line_out, string'(" "));
                write(line_out, to_int(pwm2_c_s));
                write(line_out, string'(" "));
                write(line_out, to_integer(unsigned(motor0_speed_s)));
                write(line_out, string'(" "));
                write(line_out, to_integer(unsigned(motor1_speed_s)));
                write(line_out, string'(" "));
                write(line_out, to_integer(unsigned(read_data_s)));
                write(line_out, string'(" "));
                write(line_out, to_int(read_valid_s));
                writeline(output, line_out);

            elsif cmd_v = "QUIT" then
                exit;
            end if;
        end loop;
        wait;
    end process driver_p;

end architecture cosim;