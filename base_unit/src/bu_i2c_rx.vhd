library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Base Unit I2C controller receiver:
-- The BU sends address_i with R/W='1', receives read_len_i bytes, ACKs every
-- byte except the last one, then generates STOP. sda_o uses open-drain
-- '0' pulls SDA low and '1' releases it.
entity bu_i2c_rx is
    generic (
        CLK_DIV   : positive := 250;
        MAX_BYTES : positive := 8
    );
    port (
        clk_i       : in  std_logic;
        rst_n_i     : in  std_logic;

        sda_i       : in  std_logic;
        sda_o       : out std_logic;
        scl_o       : out std_logic;

        address_i   : in  std_logic_vector(6 downto 0);
        read_len_i  : in  integer range 1 to MAX_BYTES;
        start_i     : in  std_logic;

        rx_data_o   : out std_logic_vector(7 downto 0);
        rx_valid_o  : out std_logic;

        busy_o      : out std_logic;
        done_o      : out std_logic;
        ack_error_o : out std_logic
    );
end entity bu_i2c_rx;

architecture rtl of bu_i2c_rx is
    type state_t is (
        S_IDLE,
        S_START_HIGH,
        S_START_LOW,
        S_ADDR_BIT_LOW,
        S_ADDR_BIT_HIGH,
        S_ADDR_ACK_LOW,
        S_ADDR_ACK_HIGH,
        S_RX_BIT_LOW,
        S_RX_BIT_HIGH,
        S_MASTER_ACK_LOW,
        S_MASTER_ACK_HIGH,
        S_STOP_LOW,
        S_STOP_HIGH,
        S_STOP_RELEASE,
        S_DONE
    );

    signal state_s        : state_t := S_IDLE;
    signal clk_count_s    : integer range 0 to CLK_DIV - 1 := 0;
    signal bit_count_s    : integer range 0 to 7 := 0;
    signal byte_count_s   : integer range 0 to MAX_BYTES := 0;
    signal read_len_s     : integer range 1 to MAX_BYTES := 1;
    signal address_shift_s : std_logic_vector(7 downto 0) := (others => '0');
    signal rx_shift_s     : std_logic_vector(7 downto 0) := (others => '0');
begin
    busy_o <= '0' when state_s = S_IDLE else '1';

    line_drive_p : process(state_s, address_shift_s, byte_count_s, read_len_s)
    begin
        sda_o <= '1';
        scl_o <= '1';

        case state_s is
            when S_START_HIGH =>
                sda_o <= '0';
                scl_o <= '1';
            when S_START_LOW =>
                sda_o <= '0';
                scl_o <= '0';
            when S_ADDR_BIT_LOW =>
                sda_o <= address_shift_s(7);
                scl_o <= '0';
            when S_ADDR_BIT_HIGH =>
                sda_o <= address_shift_s(7);
                scl_o <= '1';
            when S_ADDR_ACK_LOW | S_RX_BIT_LOW =>
                sda_o <= '1';
                scl_o <= '0';
            when S_ADDR_ACK_HIGH | S_RX_BIT_HIGH =>
                sda_o <= '1';
                scl_o <= '1';
            when S_MASTER_ACK_LOW =>
                if byte_count_s < read_len_s then
                    sda_o <= '0';
                else
                    sda_o <= '1';
                end if;
                scl_o <= '0';
            when S_MASTER_ACK_HIGH =>
                if byte_count_s < read_len_s then
                    sda_o <= '0';
                else
                    sda_o <= '1';
                end if;
                scl_o <= '1';
            when S_STOP_LOW =>
                sda_o <= '0';
                scl_o <= '0';
            when S_STOP_HIGH =>
                sda_o <= '0';
                scl_o <= '1';
            when others =>
                null;
        end case;
    end process line_drive_p;

    rx_p : process(clk_i)
        variable byte_v : std_logic_vector(7 downto 0);
    begin
        if rising_edge(clk_i) then
            rx_valid_o  <= '0';
            done_o      <= '0';
            ack_error_o <= '0';

            if rst_n_i = '0' then
                state_s         <= S_IDLE;
                clk_count_s     <= 0;
                bit_count_s     <= 0;
                byte_count_s    <= 0;
                read_len_s      <= 1;
                address_shift_s <= (others => '0');
                rx_shift_s      <= (others => '0');
                rx_data_o       <= (others => '0');
            else
                case state_s is
                    when S_IDLE =>
                        clk_count_s <= 0;
                        if start_i = '1' then
                            read_len_s      <= read_len_i;
                            address_shift_s <= address_i & '1';
                            bit_count_s     <= 0;
                            byte_count_s    <= 0;
                            rx_shift_s      <= (others => '0');
                            state_s         <= S_START_HIGH;
                        end if;

                    when S_DONE =>
                        done_o  <= '1';
                        state_s <= S_IDLE;

                    when others =>
                        if clk_count_s = CLK_DIV - 1 then
                            clk_count_s <= 0;

                            case state_s is
                                when S_START_HIGH =>
                                    state_s <= S_START_LOW;

                                when S_START_LOW =>
                                    state_s <= S_ADDR_BIT_LOW;

                                when S_ADDR_BIT_LOW =>
                                    state_s <= S_ADDR_BIT_HIGH;

                                when S_ADDR_BIT_HIGH =>
                                    if bit_count_s = 7 then
                                        bit_count_s <= 0;
                                        state_s     <= S_ADDR_ACK_LOW;
                                    else
                                        address_shift_s <= address_shift_s(6 downto 0) & '0';
                                        bit_count_s      <= bit_count_s + 1;
                                        state_s          <= S_ADDR_BIT_LOW;
                                    end if;

                                when S_ADDR_ACK_LOW =>
                                    state_s <= S_ADDR_ACK_HIGH;

                                when S_ADDR_ACK_HIGH =>
                                    if sda_i /= '0' then
                                        ack_error_o <= '1';
                                        state_s     <= S_STOP_LOW;
                                    else
                                        bit_count_s <= 0;
                                        rx_shift_s  <= (others => '0');
                                        state_s     <= S_RX_BIT_LOW;
                                    end if;

                                when S_RX_BIT_LOW =>
                                    state_s <= S_RX_BIT_HIGH;

                                when S_RX_BIT_HIGH =>
                                    byte_v := rx_shift_s;
                                    byte_v(7 - bit_count_s) := sda_i;
                                    rx_shift_s <= byte_v;

                                    if bit_count_s = 7 then
                                        rx_data_o    <= byte_v;
                                        rx_valid_o   <= '1';
                                        byte_count_s <= byte_count_s + 1;
                                        bit_count_s  <= 0;
                                        state_s      <= S_MASTER_ACK_LOW;
                                    else
                                        bit_count_s <= bit_count_s + 1;
                                        state_s     <= S_RX_BIT_LOW;
                                    end if;

                                when S_MASTER_ACK_LOW =>
                                    state_s <= S_MASTER_ACK_HIGH;

                                when S_MASTER_ACK_HIGH =>
                                    if byte_count_s >= read_len_s then
                                        state_s <= S_STOP_LOW;
                                    else
                                        rx_shift_s <= (others => '0');
                                        state_s    <= S_RX_BIT_LOW;
                                    end if;

                                when S_STOP_LOW =>
                                    state_s <= S_STOP_HIGH;

                                when S_STOP_HIGH =>
                                    state_s <= S_STOP_RELEASE;

                                when S_STOP_RELEASE =>
                                    state_s <= S_DONE;

                                when others =>
                                    state_s <= S_IDLE;
                            end case;
                        else
                            clk_count_s <= clk_count_s + 1;
                        end if;
                end case;
            end if;
        end if;
    end process rx_p;
end architecture rtl;
