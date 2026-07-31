library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Simple testbench for base_unit_top.vhd.
-- This testbench sends UART bytes into the RX input and checks the
-- resulting state outputs from the base unit.
--
-- The top-level DUT includes:
--   - bu_input_frontend (UART RX and command decoding)
--   - bu_sequence_controller (EEPROM sequence control)
--   - bu_output_frontend (ACK/NACK/STATUS UART TX)
--
-- The testbench does not decode the transmitted UART bytes. It only
-- checks the key state signals exposed by the top-level entity.
entity tb_base_unit_top is
end entity tb_base_unit_top;

architecture sim of tb_base_unit_top is

    -- Use the same clock and baud rate as the rest of the base_unit design.
    constant CLOCK_FREQ_HZ : integer := 50_000_000;
    constant BAUD_RATE     : integer := 115_200;

    constant CLK_PERIOD : time := 20 ns;
    constant BIT_PERIOD : time := 1 sec / BAUD_RATE; -- 8.680us for 115200 baud

    signal clk_i             : std_logic := '0';
    signal rst_i             : std_logic := '1';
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

    signal i2c_scl_o         : std_logic;
    signal i2c_sda_i         : std_logic;
    signal i2c_sda_drive_o   : std_logic;

    --------------------------------------------------------------------
    -- UART byte sender helper (8N1 format)
    --------------------------------------------------------------------
    procedure send_uart_byte(
        signal uart_line : out std_logic;
        data_byte        : in  std_logic_vector(7 downto 0)
    ) is
    begin
        -- Start bit (low)
        uart_line <= '0';
        wait for BIT_PERIOD;

        -- Send data bits, LSB first
        for i in 0 to 7 loop
            uart_line <= data_byte(i);
            wait for BIT_PERIOD;
        end loop;

        -- Stop bit (high)
        uart_line <= '1';
        wait for BIT_PERIOD;
    end procedure;

begin

    --------------------------------------------------------------------
    -- Device Under Test
    --------------------------------------------------------------------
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
            i2c_scl_o          => i2c_scl_o,
            i2c_sda_i          => i2c_sda_i,
            i2c_sda_drive_o    => i2c_sda_drive_o
        );

    --------------------------------------------------------------------
    -- Clock generation: 50 MHz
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
    -- Test stimulus sequence
    --------------------------------------------------------------------
    stimulus : process
    begin

        -- Apply reset
        rst_i <= '1';
        wait for 100 ns;
        rst_i <= '0';
        wait for 1 ms;

        ----------------------------------------------------------------
        -- TEST 1: START command with sequence ID 0x03
        -- Frame format: AA 02 01 03 CA
        ----------------------------------------------------------------
        report "TEST 1: send START command";
        send_uart_byte(uart_rx_i, x"AA");
        send_uart_byte(uart_rx_i, x"02");
        send_uart_byte(uart_rx_i, x"01");
        send_uart_byte(uart_rx_i, x"03");
        send_uart_byte(uart_rx_i, x"CA");

        wait for 2 ms;
        report "After START: sys_state=" & integer'image(to_integer(unsigned(sys_state_o))) &
               " active_seq=" & integer'image(to_integer(unsigned(active_seq_o)));

        ----------------------------------------------------------------
        -- TEST 2: STOP command
        -- Frame format: AA 01 02 1B
        ----------------------------------------------------------------
        report "TEST 2: send STOP command";
        send_uart_byte(uart_rx_i, x"AA");
        send_uart_byte(uart_rx_i, x"01");
        send_uart_byte(uart_rx_i, x"02");
        send_uart_byte(uart_rx_i, x"1B");

        wait for 2 ms;
        report "After STOP: sys_state=" & integer'image(to_integer(unsigned(sys_state_o))) &
               " active_seq=" & integer'image(to_integer(unsigned(active_seq_o)));

        ----------------------------------------------------------------
        -- TEST 3: STATUS REQUEST command
        -- Frame format: AA 01 10 65
        ----------------------------------------------------------------
        report "TEST 3: send STATUS REQUEST command";
        send_uart_byte(uart_rx_i, x"AA");
        send_uart_byte(uart_rx_i, x"01");
        send_uart_byte(uart_rx_i, x"10");
        send_uart_byte(uart_rx_i, x"65");

        wait for 3 ms;
        report "After STATUS REQ: uart_tx_en=" & std_logic'image(uart_tx_en_o) &
               " uart_tx_busy=" & std_logic'image(uart_tx_busy_o);

        ----------------------------------------------------------------
        -- TEST 4: invalid CRC command
        -- Frame format: AA 01 02 FF
        ----------------------------------------------------------------
        report "TEST 4: send invalid CRC command";
        send_uart_byte(uart_rx_i, x"AA");
        send_uart_byte(uart_rx_i, x"01");
        send_uart_byte(uart_rx_i, x"02");
        send_uart_byte(uart_rx_i, x"FF");

        wait for 2 ms;
        report "After invalid CRC: sys_state=" & integer'image(to_integer(unsigned(sys_state_o))) &
               " active_seq=" & integer'image(to_integer(unsigned(active_seq_o)));

        report "Simulation finished.";
        wait;
    end process;

end architecture sim;
