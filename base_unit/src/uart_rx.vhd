library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- ============================================================================
-- UART Receiver
-- 8 data bits, no parity, 1 stop bit (8N1)
-- Default baud rate: 115200 bit/s, as required by the Robot Controller spec.
--
-- Output behaviour:
--   rx_valid_o pulses high for 1 clock when a full byte was received correctly.
--   rx_data_o contains that received byte.
--   framing_error_o pulses high if the stop bit is wrong.
-- ============================================================================

entity uart_rx is
    generic (
        CLOCK_FREQ_HZ : positive := 50_000_000;
        BAUD_RATE     : positive := 115_200
    );
    port (
        clk_i           : in  std_logic;
        rst_i           : in  std_logic;

        uart_rx_i       : in  std_logic;

        rx_data_o       : out std_logic_vector(7 downto 0);
        rx_valid_o      : out std_logic;
        framing_error_o : out std_logic;
        busy_o          : out std_logic
    );
end entity uart_rx;

architecture rtl of uart_rx is

    constant C_CLKS_PER_BIT : positive := CLOCK_FREQ_HZ / BAUD_RATE;
    constant C_HALF_BIT     : positive := C_CLKS_PER_BIT / 2;

    type state_t is (
        S_IDLE,
        S_START_BIT,
        S_DATA_BITS,
        S_STOP_BIT
    );

    signal state_s      : state_t := S_IDLE;
    signal clk_count_s  : integer range 0 to C_CLKS_PER_BIT := 0;
    signal bit_index_s  : integer range 0 to 7 := 0;
    signal rx_shift_s   : std_logic_vector(7 downto 0) := (others => '0');

    -- Two flip-flop synchronizer for the asynchronous RX line.
    signal rx_meta_s    : std_logic := '1';
    signal rx_sync_s    : std_logic := '1';

begin

    busy_o <= '1' when state_s /= S_IDLE else '0';

    sync_p : process(clk_i)
    begin
        if rising_edge(clk_i) then
            if rst_i = '1' then
                rx_meta_s <= '1';
                rx_sync_s <= '1';
            else
                rx_meta_s <= uart_rx_i;
                rx_sync_s <= rx_meta_s;
            end if;
        end if;
    end process sync_p;

    rx_p : process(clk_i)
    begin
        if rising_edge(clk_i) then

            rx_valid_o      <= '0';
            framing_error_o <= '0';

            if rst_i = '1' then
                state_s      <= S_IDLE;
                clk_count_s  <= 0;
                bit_index_s  <= 0;
                rx_shift_s   <= (others => '0');
                rx_data_o    <= (others => '0');
                rx_valid_o   <= '0';

            else
                case state_s is

                    when S_IDLE =>
                        clk_count_s <= 0;
                        bit_index_s <= 0;

                        -- UART line is idle high. A start bit is falling to 0.
                        if rx_sync_s = '0' then
                            state_s <= S_START_BIT;
                        end if;

                    when S_START_BIT =>
                        -- Sample in the middle of the start bit.
                        if clk_count_s = C_HALF_BIT then
                            if rx_sync_s = '0' then
                                clk_count_s <= 0;
                                state_s <= S_DATA_BITS;
                            else
                                -- False start bit / noise.
                                state_s <= S_IDLE;
                            end if;
                        else
                            clk_count_s <= clk_count_s + 1;
                        end if;

                    when S_DATA_BITS =>
                        -- Sample every bit period. UART sends LSB first.
                        if clk_count_s = C_CLKS_PER_BIT - 1 then
                            clk_count_s <= 0;
                            rx_shift_s(bit_index_s) <= rx_sync_s;

                            if bit_index_s = 7 then
                                bit_index_s <= 0;
                                state_s <= S_STOP_BIT;
                            else
                                bit_index_s <= bit_index_s + 1;
                            end if;
                        else
                            clk_count_s <= clk_count_s + 1;
                        end if;

                    when S_STOP_BIT =>
                        if clk_count_s = C_CLKS_PER_BIT - 1 then
                            clk_count_s <= 0;

                            if rx_sync_s = '1' then
                                rx_data_o  <= rx_shift_s;
                                rx_valid_o <= '1';
                            else
                                framing_error_o <= '1';
                            end if;

                            state_s <= S_IDLE;
                        else
                            clk_count_s <= clk_count_s + 1;
                        end if;

                    when others =>
                        state_s <= S_IDLE;

                end case;
            end if;
        end if;
    end process rx_p;

end architecture rtl;
