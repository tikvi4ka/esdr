
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tb_bu_input_frontend is
end entity;

architecture sim of tb_bu_input_frontend is

    constant CLOCK_FREQ_HZ : integer := 50_000_000;
    constant BAUD_RATE     : integer := 115_200;

    constant CLK_PERIOD : time := 20 ns;
    constant BIT_PERIOD : time := 8680 ns;

    signal clk_i      : std_logic := '0';
    signal rst_i      : std_logic := '1';
    signal uart_rx_i  : std_logic := '1';

    signal frame_valid_o      : std_logic;
    signal crc_ok_o           : std_logic;
    signal cmd_valid_o        : std_logic;
    signal cmd_type_o         : std_logic_vector(7 downto 0);
    signal seq_id_o           : std_logic_vector(7 downto 0);
    signal error_code_o       : std_logic_vector(7 downto 0);
    signal ack_required_o     : std_logic;
    signal nack_required_o    : std_logic;
    signal status_required_o  : std_logic;

    signal cmd_start_o        : std_logic;
    signal cmd_stop_o         : std_logic;
    signal cmd_pause_o        : std_logic;
    signal cmd_resume_o       : std_logic;
    signal cmd_status_req_o   : std_logic;
    signal cmd_reset_error_o  : std_logic;

    signal uart_rx_busy_o     : std_logic;
    signal uart_framing_err_o : std_logic;

    --------------------------------------------------------------------
    -- UART transmit helper (8N1)
    --------------------------------------------------------------------
    procedure send_uart_byte(
        signal uart_line : out std_logic;
        data_byte : in std_logic_vector(7 downto 0)
    ) is
    begin
        -- Start bit
        uart_line <= '0';
        wait for BIT_PERIOD;

        -- Data bits (LSB first)
        for i in 0 to 7 loop
            uart_line <= data_byte(i);
            wait for BIT_PERIOD;
        end loop;

        -- Stop bit
        uart_line <= '1';
        wait for BIT_PERIOD;
    end procedure;

begin

    --------------------------------------------------------------------
    -- DUT
    --------------------------------------------------------------------
    dut : entity work.bu_input_frontend
        generic map (
            CLOCK_FREQ_HZ => CLOCK_FREQ_HZ,
            BAUD_RATE     => BAUD_RATE
        )
        port map (
            clk_i               => clk_i,
            rst_i               => rst_i,
            uart_rx_i           => uart_rx_i,

            frame_valid_o       => frame_valid_o,
            crc_ok_o            => crc_ok_o,
            cmd_valid_o         => cmd_valid_o,
            cmd_type_o          => cmd_type_o,
            seq_id_o            => seq_id_o,
            error_code_o        => error_code_o,
            ack_required_o      => ack_required_o,
            nack_required_o     => nack_required_o,
            status_required_o   => status_required_o,

            cmd_start_o         => cmd_start_o,
            cmd_stop_o          => cmd_stop_o,
            cmd_pause_o         => cmd_pause_o,
            cmd_resume_o        => cmd_resume_o,
            cmd_status_req_o    => cmd_status_req_o,
            cmd_reset_error_o   => cmd_reset_error_o,

            uart_rx_busy_o      => uart_rx_busy_o,
            uart_framing_err_o  => uart_framing_err_o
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
        -- TEST 1: START command
        -- AA 02 01 03 CA
        ----------------------------------------------------------------
        send_uart_byte(uart_rx_i, x"AA");
        send_uart_byte(uart_rx_i, x"02");
        send_uart_byte(uart_rx_i, x"01");
        send_uart_byte(uart_rx_i, x"03");
        send_uart_byte(uart_rx_i, x"CA");

        wait for 1 ms;

        ----------------------------------------------------------------
        -- TEST 2: STOP command
        -- AA 01 02 1B
        ----------------------------------------------------------------
        send_uart_byte(uart_rx_i, x"AA");
        send_uart_byte(uart_rx_i, x"01");
        send_uart_byte(uart_rx_i, x"02");
        send_uart_byte(uart_rx_i, x"1B");

        wait for 1 ms;

        ----------------------------------------------------------------
        -- TEST 3: PAUSE command
        -- AA 01 03 1C
        ----------------------------------------------------------------
        send_uart_byte(uart_rx_i, x"AA");
        send_uart_byte(uart_rx_i, x"01");
        send_uart_byte(uart_rx_i, x"03");
        send_uart_byte(uart_rx_i, x"1C");

        wait for 1 ms;

        ----------------------------------------------------------------
        -- TEST 4: RESUME command
        -- AA 01 04 09
        ----------------------------------------------------------------
        send_uart_byte(uart_rx_i, x"AA");
        send_uart_byte(uart_rx_i, x"01");
        send_uart_byte(uart_rx_i, x"04");
        send_uart_byte(uart_rx_i, x"09");

        wait for 1 ms;

        ----------------------------------------------------------------
        -- TEST 5: STATUS REQUEST
        -- AA 01 10 65
        ----------------------------------------------------------------
        send_uart_byte(uart_rx_i, x"AA");
        send_uart_byte(uart_rx_i, x"01");
        send_uart_byte(uart_rx_i, x"10");
        send_uart_byte(uart_rx_i, x"65");

        wait for 1 ms;

        ----------------------------------------------------------------
        -- TEST 6: RESET ERROR
        -- AA 01 20 F5
        ----------------------------------------------------------------
        send_uart_byte(uart_rx_i, x"AA");
        send_uart_byte(uart_rx_i, x"01");
        send_uart_byte(uart_rx_i, x"20");
        send_uart_byte(uart_rx_i, x"F5");

        wait for 1 ms;

        ----------------------------------------------------------------
        -- TEST 7: CRC ERROR (intentional fail)
        ----------------------------------------------------------------
        send_uart_byte(uart_rx_i, x"AA");
        send_uart_byte(uart_rx_i, x"01");
        send_uart_byte(uart_rx_i, x"02");
        send_uart_byte(uart_rx_i, x"FF");

        wait for 100 us;

        report "Simulation finished.";
        wait;

    end process;

end architecture sim;

