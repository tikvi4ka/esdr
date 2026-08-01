library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

package i2c_pkg is
    type frame_t is array (0 to 7) of std_logic_vector(7 downto 0);
end package i2c_pkg;

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.i2c_pkg.all;

-- Base Unit I2C controller transmitter:
-- sda_o: '0' pulls SDA low and '1' releases it
-- The containing top level must combine it with the target drive signal and a
-- pull-up. SCL is generated directly by this controller.

entity bu_i2c_tx is
    generic (
        CLK_DIV : positive := 250  -- system clocks per SCL half-period
    );
    port (
        clk_i        : in  std_logic;
        rst_n_i      : in  std_logic;

        sda_i        : in  std_logic;
        sda_o        : out std_logic;
        scl_o        : out std_logic;

        address_i    : in  std_logic_vector(6 downto 0);
        rw_i         : in  std_logic;  -- normally '0'; reads use bu_i2c_rx

        frame_data_i : in  frame_t;
        frame_len_i  : in  integer range 0 to 8;

        start_i      : in  std_logic;
        busy_o       : out std_logic;
        done_o       : out std_logic;
        ack_error_o  : out std_logic
    );
end entity bu_i2c_tx;

architecture rtl of bu_i2c_tx is
    type state_t is (
        S_IDLE,
        S_START_HIGH,
        S_START_LOW,
        S_BIT_LOW,
        S_BIT_HIGH,
        S_ACK_LOW,
        S_ACK_HIGH,
        S_STOP_LOW,
        S_STOP_HIGH,
        S_STOP_RELEASE,
        S_DONE
    );

    signal state_s        : state_t := S_IDLE;
    signal clk_count_s    : integer range 0 to CLK_DIV - 1 := 0;
    signal bit_count_s    : integer range 0 to 7 := 0;
    signal byte_index_s   : integer range 0 to 7 := 0;
    signal sending_addr_s : std_logic := '1';
    signal shift_reg_s    : std_logic_vector(7 downto 0) := (others => '0');

    -- Transaction inputs are latched when start_i is accepted.
    signal frame_data_s   : frame_t := (others => (others => '0'));
    signal frame_len_s    : integer range 0 to 8 := 0;
begin
    busy_o <= '0' when state_s = S_IDLE else '1';

    -- I2C line values for each half-cycle state.
    line_drive_p : process(state_s, shift_reg_s)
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
            when S_BIT_LOW =>
                sda_o <= shift_reg_s(7);
                scl_o <= '0';
            when S_BIT_HIGH =>
                sda_o <= shift_reg_s(7);
                scl_o <= '1';
            when S_ACK_LOW =>
                sda_o <= '1';
                scl_o <= '0';
            when S_ACK_HIGH =>
                sda_o <= '1';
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

    tx_p : process(clk_i)
    begin
        if rising_edge(clk_i) then
            done_o      <= '0';
            ack_error_o <= '0';

            if rst_n_i = '0' then
                state_s        <= S_IDLE;
                clk_count_s    <= 0;
                bit_count_s    <= 0;
                byte_index_s   <= 0;
                sending_addr_s <= '1';
                shift_reg_s    <= (others => '0');
                frame_data_s   <= (others => (others => '0'));
                frame_len_s    <= 0;
            else
                case state_s is
                    when S_IDLE =>
                        clk_count_s <= 0;
                        if start_i = '1' then
                            frame_data_s   <= frame_data_i;
                            frame_len_s    <= frame_len_i;
                            shift_reg_s    <= address_i & rw_i;
                            bit_count_s    <= 0;
                            byte_index_s   <= 0;
                            sending_addr_s <= '1';
                            state_s        <= S_START_HIGH;
                        end if;

                    when S_DONE =>
                        done_o   <= '1';
                        state_s  <= S_IDLE;

                    when others =>
                        if clk_count_s = CLK_DIV - 1 then
                            clk_count_s <= 0;

                            case state_s is
                                when S_START_HIGH =>
                                    state_s <= S_START_LOW;

                                when S_START_LOW =>
                                    state_s <= S_BIT_LOW;

                                when S_BIT_LOW =>
                                    state_s <= S_BIT_HIGH;

                                when S_BIT_HIGH =>
                                    if bit_count_s = 7 then
                                        bit_count_s <= 0;
                                        state_s     <= S_ACK_LOW;
                                    else
                                        shift_reg_s <= shift_reg_s(6 downto 0) & '0';
                                        bit_count_s <= bit_count_s + 1;
                                        state_s     <= S_BIT_LOW;
                                    end if;

                                when S_ACK_LOW =>
                                    state_s <= S_ACK_HIGH;

                                when S_ACK_HIGH =>
                                    if sda_i /= '0' then
                                        ack_error_o <= '1';
                                        state_s     <= S_STOP_LOW;
                                    elsif sending_addr_s = '1' then
                                        if frame_len_s = 0 then
                                            state_s <= S_STOP_LOW;
                                        else
                                            shift_reg_s    <= frame_data_s(0);
                                            byte_index_s   <= 0;
                                            sending_addr_s <= '0';
                                            state_s        <= S_BIT_LOW;
                                        end if;
                                    elsif byte_index_s + 1 >= frame_len_s then
                                        state_s <= S_STOP_LOW;
                                    else
                                        byte_index_s <= byte_index_s + 1;
                                        shift_reg_s  <= frame_data_s(byte_index_s + 1);
                                        state_s      <= S_BIT_LOW;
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
    end process tx_p;
end architecture rtl;
