library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

-- ============================================================================
-- Co-simulation driver: Base Unit
--
-- Wraps base_unit_top UNTOUCHED. External protocol operates at the decoded
-- command level (cmd_type/seq_id, matching the Robot Controller Interface
-- Specification's own command byte values) - this process bit-bangs real
-- UART onto base_unit_top's uart_rx_i internally, via a proper clocked FSM
-- (not testbench-style "wait for", to avoid mixing blocking stdin reads
-- with independent wait-driven processes).
--
-- Protocol (one line per call, stdin/stdout):
--   STEP <n_cycles> <trigger:0/1> <cmd_type> <seq_id> <sda_bus_in:0/1>
--   -> RESULT <scl_o> <sda_drive_o> <uart_busy> <sys_state> <active_seq> <error_code> <tool_flags>
--   QUIT
--
-- cmd_type values (match Robot Controller Interface Specification):
--   1 = START (seq_id used as payload)   2 = STOP     3 = PAUSE
--   4 = RESUME                          16 = STATUS_REQ   32 = RESET_ERROR
--   0 = no command this call (just advance clock / feed sda_bus_in)
--
-- IMPORTANT step-size note: during any I2C activity (sys_state != Idle),
-- call with n_cycles=1 and exchange sda_bus_in <-> sda_drive_o with the
-- Tool Controller driver EVERY call, or bit-level I2C transitions will be
-- missed. Larger n_cycles is only safe while both sides report idle.
-- ============================================================================

entity cosim_base_unit is
end entity cosim_base_unit;

architecture cosim of cosim_base_unit is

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

    -- DUT signals
    signal clk_i    : std_logic := '0';
    signal rst_i    : std_logic := '1';
    signal uart_rx_i: std_logic := '1';

    signal uart_tx_o          : std_logic;
    signal uart_tx_en_o       : std_logic;
    signal uart_rx_busy_o     : std_logic;
    signal uart_tx_busy_o     : std_logic;
    signal uart_framing_err_o : std_logic;

    signal sys_state_o  : std_logic_vector(7 downto 0);
    signal active_seq_o : std_logic_vector(7 downto 0);
    signal error_code_o : std_logic_vector(7 downto 0);
    signal tool_flags_o : std_logic_vector(7 downto 0);

    signal i2c_scl_s       : std_logic;
    signal i2c_sda_i       : std_logic := '1';
    signal i2c_sda_drive_s : std_logic;

    -- Internal UART sender FSM
    type uart_state_t is (S_IDLE, S_START_BIT, S_DATA_BITS, S_STOP_BIT);
    signal uart_state_s   : uart_state_t := S_IDLE;
    signal bit_timer_s    : integer range 0 to CLKS_PER_BIT - 1 := 0;
    signal bit_idx_s      : integer range 0 to 7 := 0;
    signal byte_idx_s     : integer range 0 to 4 := 0;
    signal frame_s        : frame_bytes_t := (others => (others => '0'));
    signal frame_len_s    : integer range 0 to 5 := 0;
    signal shift_s        : std_logic_vector(7 downto 0) := (others => '0');
    signal uart_busy_s    : std_logic;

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

    uart_busy_s <= '0' when uart_state_s = S_IDLE else '1';

    ----------------------------------------------------------------------
    -- DUT: Base Unit, untouched
    ----------------------------------------------------------------------
    dut : entity work.base_unit_top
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
            i2c_sda_i          => i2c_sda_i,
            i2c_sda_drive_o    => i2c_sda_drive_s
        );

    ----------------------------------------------------------------------
    -- uart_rx_i combinational output (matches this codebase's existing
    -- line_drive_p pattern, e.g. bu_i2c_tx)
    ----------------------------------------------------------------------
    uart_line_p : process(uart_state_s, shift_s, bit_idx_s)
    begin
        uart_rx_i <= '1';  -- idle / stop bit level
        case uart_state_s is
            when S_START_BIT => uart_rx_i <= '0';
            when S_DATA_BITS => uart_rx_i <= shift_s(bit_idx_s);
            when others      => null;
        end case;
    end process uart_line_p;

    ----------------------------------------------------------------------
    -- UART sender FSM: builds a frame from cmd_type_reg_s/seq_id_reg_s on
    -- start_send_s, then bit-bangs it out at real UART timing.
    ----------------------------------------------------------------------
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
                        frame_s     <= frame_v;
                        frame_len_s <= len_v;
                        shift_s     <= frame_v(0);
                        byte_idx_s  <= 0;
                        bit_idx_s   <= 0;
                        bit_timer_s <= 0;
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

    ----------------------------------------------------------------------
    -- STEP protocol driver
    ----------------------------------------------------------------------
    driver_p : process
        variable line_in, line_out : line;
        variable cmd_v       : string(1 to 4);
        variable n_cycles_v  : integer;
        variable trigger_v   : integer;
        variable cmd_type_v  : integer;
        variable seq_id_v    : integer;
        variable sda_in_v    : integer;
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
                read(line_in, sda_in_v);

                i2c_sda_i      <= to_sl(sda_in_v);
                cmd_type_reg_s <= std_logic_vector(to_unsigned(cmd_type_v, 8));
                seq_id_reg_s   <= std_logic_vector(to_unsigned(seq_id_v, 8));
                start_send_s   <= to_sl(trigger_v);

                for i in 1 to n_cycles_v loop
                    clk_i <= '0';
                    wait for CLK_PERIOD / 2;
                    clk_i <= '1';
                    wait for CLK_PERIOD / 2;
                    if i = 1 then
                        start_send_s <= '0';
                    end if;
                end loop;

                write(line_out, string'("RESULT "));
                write(line_out, to_int(i2c_scl_s));
                write(line_out, string'(" "));
                write(line_out, to_int(i2c_sda_drive_s));
                write(line_out, string'(" "));
                write(line_out, to_int(uart_busy_s));
                write(line_out, string'(" "));
                write(line_out, to_integer(unsigned(sys_state_o)));
                write(line_out, string'(" "));
                write(line_out, to_integer(unsigned(active_seq_o)));
                write(line_out, string'(" "));
                write(line_out, to_integer(unsigned(error_code_o)));
                write(line_out, string'(" "));
                write(line_out, to_integer(unsigned(tool_flags_o)));
                writeline(output, line_out);

            elsif cmd_v = "QUIT" then
                exit;
            end if;
        end loop;
        wait;
    end process driver_p;

end architecture cosim;