library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.i2c_pkg.all;

-- Tool Controller I2C target transmitter:
-- Sends frame_data_i when the Base Unit addresses I2C_ADDRESS with R/W='1'
entity tc_i2c_tx is
    generic (
        I2C_ADDRESS : std_logic_vector(6 downto 0) := "1000010"  -- 0x42
    );
    port (
        clk_i        : in  std_logic;
        rst_n_i      : in  std_logic;

        scl_i        : in  std_logic;
        sda_i        : in  std_logic;
        sda_drive_o  : out std_logic;  -- '0' pulls SDA low; '1' releases it

        frame_data_i : in  frame_t;
        frame_len_i  : in  integer range 0 to 8;

        busy_o       : out std_logic;
        done_o       : out std_logic;
        ack_error_o  : out std_logic
    );
end entity tc_i2c_tx;

architecture rtl of tc_i2c_tx is
    type state_t is (
        S_IDLE,
        S_ADDR_BITS,
        S_ADDR_ACK_WAIT_LOW,
        S_ADDR_ACK_LOW,
        S_ADDR_ACK_HIGH,
        S_DATA_BITS,
        S_MASTER_ACK_WAIT_HIGH,
        S_MASTER_ACK_HIGH,
        S_WAIT_STOP,
        S_IGNORE
    );

    signal state_s       : state_t := S_IDLE;
    signal scl_prev_s    : std_logic := '1';
    signal sda_prev_s    : std_logic := '1';
    signal bit_count_s   : integer range 0 to 7 := 0;
    signal byte_index_s  : integer range 0 to 7 := 0;
    signal addr_reg_s    : std_logic_vector(7 downto 0) := (others => '0');
    signal shift_reg_s   : std_logic_vector(7 downto 0) := (others => '0');
    signal master_ack_s  : std_logic := '1';
    signal frame_data_s  : frame_t := (others => (others => '0'));
    signal frame_len_s   : integer range 0 to 8 := 0;
begin
    busy_o <= '0' when state_s = S_IDLE else '1';

    line_drive_p : process(state_s, shift_reg_s)
    begin
        sda_drive_o <= '1';
        case state_s is
            when S_ADDR_ACK_LOW | S_ADDR_ACK_HIGH =>
                sda_drive_o <= '0';
            when S_DATA_BITS =>
                if shift_reg_s(7) = '0' then
                    sda_drive_o <= '0';
                end if;
            when others =>
                null;
        end case;
    end process line_drive_p;

    tx_p : process(clk_i)
        variable scl_rise_v  : boolean;
        variable scl_fall_v  : boolean;
        variable start_det_v : boolean;
        variable stop_det_v  : boolean;
    begin
        if rising_edge(clk_i) then
            scl_rise_v  := scl_prev_s = '0' and scl_i = '1';
            scl_fall_v  := scl_prev_s = '1' and scl_i = '0';
            start_det_v := sda_prev_s = '1' and sda_i = '0' and scl_i = '1';
            stop_det_v  := sda_prev_s = '0' and sda_i = '1' and scl_i = '1';

            scl_prev_s <= scl_i;
            sda_prev_s <= sda_i;
            done_o      <= '0';
            ack_error_o <= '0';

            if rst_n_i = '0' then
                state_s      <= S_IDLE;
                scl_prev_s   <= '1';
                sda_prev_s   <= '1';
                bit_count_s  <= 0;
                byte_index_s <= 0;
                addr_reg_s   <= (others => '0');
                shift_reg_s  <= (others => '0');
                master_ack_s <= '1';
                frame_data_s <= (others => (others => '0'));
                frame_len_s  <= 0;
            elsif start_det_v then
                state_s      <= S_ADDR_BITS;
                bit_count_s  <= 0;
                byte_index_s <= 0;
                addr_reg_s   <= (others => '0');
                frame_data_s <= frame_data_i;
                frame_len_s  <= frame_len_i;
            elsif stop_det_v then
                if state_s = S_WAIT_STOP then
                    done_o <= '1';
                end if;
                state_s <= S_IDLE;
            else
                case state_s is
                    when S_IDLE =>
                        null;

                    when S_ADDR_BITS =>
                        if scl_rise_v then
                            addr_reg_s(7 - bit_count_s) <= sda_i;
                            if bit_count_s = 7 then
                                bit_count_s <= 0;
                                if addr_reg_s(7 downto 1) = I2C_ADDRESS and
                                   sda_i = '1' and frame_len_s > 0 then
                                    state_s <= S_ADDR_ACK_WAIT_LOW;
                                else
                                    state_s <= S_IGNORE;
                                end if;
                            else
                                bit_count_s <= bit_count_s + 1;
                            end if;
                        end if;

                    when S_ADDR_ACK_WAIT_LOW =>
                        if scl_fall_v then
                            state_s <= S_ADDR_ACK_LOW;
                        end if;

                    when S_ADDR_ACK_LOW =>
                        if scl_rise_v then
                            state_s <= S_ADDR_ACK_HIGH;
                        end if;

                    when S_ADDR_ACK_HIGH =>
                        if scl_fall_v then
                            shift_reg_s  <= frame_data_s(0);
                            byte_index_s <= 0;
                            bit_count_s  <= 0;
                            state_s      <= S_DATA_BITS;
                        end if;

                    when S_DATA_BITS =>
                        -- Shift only after the controller has sampled the bit.
                        if scl_fall_v then
                            if bit_count_s = 7 then
                                bit_count_s <= 0;
                                state_s     <= S_MASTER_ACK_WAIT_HIGH;
                            else
                                shift_reg_s <= shift_reg_s(6 downto 0) & '0';
                                bit_count_s <= bit_count_s + 1;
                            end if;
                        end if;

                    when S_MASTER_ACK_WAIT_HIGH =>
                        if scl_rise_v then
                            master_ack_s <= sda_i;
                            state_s      <= S_MASTER_ACK_HIGH;
                        end if;

                    when S_MASTER_ACK_HIGH =>
                        if scl_fall_v then
                            if master_ack_s = '0' and
                               byte_index_s + 1 < frame_len_s then
                                byte_index_s <= byte_index_s + 1;
                                shift_reg_s  <= frame_data_s(byte_index_s + 1);
                                bit_count_s  <= 0;
                                state_s      <= S_DATA_BITS;
                            else
                                if master_ack_s = '0' or
                                   byte_index_s + 1 < frame_len_s then
                                    ack_error_o <= '1';
                                end if;
                                state_s <= S_WAIT_STOP;
                            end if;
                        end if;

                    when S_WAIT_STOP | S_IGNORE =>
                        null;
                end case;
            end if;
        end if;
    end process tx_p;
end architecture rtl;
