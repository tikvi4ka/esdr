library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Tool Controller I2C target receiver:
-- Accepts controller-write transactions addressed to I2C_ADDRESS and emits
-- one rx_valid_o pulse for each received data byte
entity tc_i2c_rx is
    generic (
        I2C_ADDRESS : std_logic_vector(6 downto 0) := "1000010"  -- 0x42
    );
    port (
        clk_i       : in  std_logic;
        rst_n_i     : in  std_logic;

        scl_i       : in  std_logic;
        sda_i       : in  std_logic;
        sda_drive_o : out std_logic;  -- '0' pulls SDA low; '1' releases it

        rx_data_o   : out std_logic_vector(7 downto 0);
        rx_valid_o  : out std_logic;

        busy_o      : out std_logic;
        error_o     : out std_logic
    );
end entity tc_i2c_rx;

architecture rtl of tc_i2c_rx is
    type state_t is (
        S_IDLE,
        S_ADDR_BITS,
        S_ADDR_ACK_WAIT_LOW,
        S_ADDR_ACK_LOW,
        S_ADDR_ACK_HIGH,
        S_DATA_BITS,
        S_DATA_ACK_WAIT_LOW,
        S_DATA_ACK_LOW,
        S_DATA_ACK_HIGH,
        S_IGNORE
    );

    signal state_s     : state_t := S_IDLE;
    signal scl_prev_s  : std_logic := '1';
    signal sda_prev_s  : std_logic := '1';
    signal bit_count_s : integer range 0 to 7 := 0;
    signal addr_reg_s  : std_logic_vector(7 downto 0) := (others => '0');
    signal data_reg_s  : std_logic_vector(7 downto 0) := (others => '0');
begin
    busy_o      <= '0' when state_s = S_IDLE else '1';
    sda_drive_o <= '0' when state_s = S_ADDR_ACK_LOW or
                              state_s = S_ADDR_ACK_HIGH or
                              state_s = S_DATA_ACK_LOW or
                              state_s = S_DATA_ACK_HIGH
                   else '1';

    rx_p : process(clk_i)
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
            rx_valid_o <= '0';
            error_o    <= '0';

            if rst_n_i = '0' then
                state_s     <= S_IDLE;
                scl_prev_s  <= '1';
                sda_prev_s  <= '1';
                bit_count_s <= 0;
                addr_reg_s  <= (others => '0');
                data_reg_s  <= (others => '0');
                rx_data_o   <= (others => '0');
            elsif start_det_v then
                state_s     <= S_ADDR_BITS;
                bit_count_s <= 0;
                addr_reg_s  <= (others => '0');
                data_reg_s  <= (others => '0');
            elsif stop_det_v then
                state_s     <= S_IDLE;
                bit_count_s <= 0;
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
                                   sda_i = '0' then
                                    state_s <= S_ADDR_ACK_WAIT_LOW;
                                else
                                    error_o <= '1';
                                    state_s <= S_IGNORE;
                                end if;
                            else
                                bit_count_s <= bit_count_s + 1;
                            end if;
                        end if;

                    -- Wait for the falling edge after the R/W bit before
                    -- asserting ACK. SDA must never change while SCL is high.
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
                            data_reg_s  <= (others => '0');
                            bit_count_s <= 0;
                            state_s     <= S_DATA_BITS;
                        end if;

                    when S_DATA_BITS =>
                        if scl_rise_v then
                            data_reg_s(7 - bit_count_s) <= sda_i;
                            if bit_count_s = 7 then
                                bit_count_s <= 0;
                                state_s     <= S_DATA_ACK_WAIT_LOW;
                            else
                                bit_count_s <= bit_count_s + 1;
                            end if;
                        end if;

                    when S_DATA_ACK_WAIT_LOW =>
                        if scl_fall_v then
                            state_s <= S_DATA_ACK_LOW;
                        end if;

                    when S_DATA_ACK_LOW =>
                        if scl_rise_v then
                            state_s <= S_DATA_ACK_HIGH;
                        end if;

                    when S_DATA_ACK_HIGH =>
                        if scl_fall_v then
                            rx_data_o   <= data_reg_s;
                            rx_valid_o  <= '1';
                            data_reg_s  <= (others => '0');
                            bit_count_s <= 0;
                            state_s     <= S_DATA_BITS;
                        end if;

                    when S_IGNORE =>
                        null;
                end case;
            end if;
        end if;
    end process rx_p;
end architecture rtl;
