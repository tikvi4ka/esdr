library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tb_bu_output_frontend is
end entity;

architecture tb of tb_bu_output_frontend is

    --------------------------------------------------------------------
    -- Clock
    --------------------------------------------------------------------
    constant CLK_PERIOD : time := 20 ns; -- 50 MHz

    --------------------------------------------------------------------
    -- DUT signals
    --------------------------------------------------------------------
    signal clk_i : std_logic := '0';
    signal rst_i : std_logic := '0';

    signal send_ack_i    : std_logic := '0';
    signal send_nack_i   : std_logic := '0';
    signal send_status_i : std_logic := '0';

    signal sys_state_i   : std_logic_vector(7 downto 0) := (others => '0');
    signal active_seq_i  : std_logic_vector(7 downto 0) := (others => '0');
    signal error_code_i  : std_logic_vector(7 downto 0) := (others => '0');
    signal tool_flags_i  : std_logic_vector(7 downto 0) := (others => '0');
    signal nack_error_i  : std_logic_vector(7 downto 0) := (others => '0');

    signal uart_tx_o : std_logic;
    signal tx_en_o   : std_logic;
    signal tx_busy_o : std_logic;

begin

    --------------------------------------------------------------------
    -- DUT
    --------------------------------------------------------------------
    dut : entity work.bu_output_frontend
    port map (
        clk_i => clk_i,
        rst_i => rst_i,

        send_ack_i    => send_ack_i,
        send_nack_i   => send_nack_i,
        send_status_i => send_status_i,

        sys_state_i   => sys_state_i,
        active_seq_i  => active_seq_i,
        error_code_i  => error_code_i,
        tool_flags_i  => tool_flags_i,
        nack_error_i  => nack_error_i,

        uart_tx_o => uart_tx_o,
        tx_en_o   => tx_en_o,
        tx_busy_o => tx_busy_o
    );

    --------------------------------------------------------------------
    -- Clock generation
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
    stimulus_proc : process
    begin

        ----------------------------------------------------------------
        -- Reset
        ----------------------------------------------------------------
        rst_i <= '1';
        wait for 100 ns;
        rst_i <= '0';

        wait for 1 ms;

        ----------------------------------------------------------------
        -- TEST 1: ACK
        ----------------------------------------------------------------
        send_ack_i <= '1';
        wait for CLK_PERIOD;
        send_ack_i <= '0';

        wait for 3 ms;

        ----------------------------------------------------------------
        -- TEST 2: NACK (CRC ERROR)
        ----------------------------------------------------------------
        nack_error_i <= x"06";

        send_nack_i <= '1';
        wait for CLK_PERIOD;
        send_nack_i <= '0';

        wait for 3 ms;

        ----------------------------------------------------------------
        -- TEST 3: STATUS
        ----------------------------------------------------------------
        sys_state_i  <= x"01";
        active_seq_i <= x"03";
        error_code_i <= x"00";
        tool_flags_i <= x"02";

        send_status_i <= '1';
        wait for CLK_PERIOD;
        send_status_i <= '0';

        wait for 5 ms;

        report "Simulation finished.";

        wait;
    end process;

end architecture;