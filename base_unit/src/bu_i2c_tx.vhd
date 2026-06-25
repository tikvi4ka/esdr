library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- https://www.nxp.com/docs/en/user-guide/UM10204.pdf
-- for single transmitter needs:
-- START condition 
-- STOP condition
-- ACK/NACK
-- 7-bit target address 

entity bu_i2c_tx is
    port (
        clk_i       : in  std_logic;
        rst_n_i     : in  std_logic;

        sda_i       : in  std_logic;
        sda_o       : out std_logic;
        scl_o       : out std_logic;

        address_i   : in  std_logic_vector(6 downto 0);
        rw_i        : in  std_logic;
        data_i      : in  std_logic_vector(7 downto 0);

        start_i     : in  std_logic;
        busy_o      : out std_logic;
        done_o      : out std_logic;
        ack_error_o : out std_logic
    );
end entity;

architecture rtl of bu_i2c_tx is

    type tx_state_t is (
        IDLE,
        START,
        LOAD_ADDR,
        SEND_ADDR,
        ACK_ADDR,
        LOAD_DATA,
        SEND_DATA,
        ACK_DATA,
        STOP,
        DONE
    );

    signal state      : tx_state_t;
    signal shift_reg  : std_logic_vector(7 downto 0);
    signal bit_cnt    : integer range 0 to 7;

begin

    i2c_tx_proc : process(clk_i, rst_n_i)
    begin 

        if rst_n_i = '0' then
            state <= IDLE;
            shift_reg <= (others => '0');
            bit_cnt <= 0;
            sda_o <= '1';
            scl_o <= '1';
            busy_o <= '0';
            done_o <= '0';
            ack_error_o <= '0';
 
        elsif rising_edge(clk_i) then

            shift_reg <= shift_reg(6 downto 0) & sda_i;

            if (bit_cnt = 7) then
                bit_cnt <= 0;
            else
                bit_cnt <= bit_cnt + 1;
            end if;

            if (bit_cnt = 7) then
                case state is
                    when IDLE =>
                        if (start_i = '1') then
                            state <= START;
                        end if;

                    when START =>
                        sda_o <= '0';
                        scl_o <= '1';
                        state <= LOAD_ADDR;

                    when LOAD_ADDR =>
                        shift_reg <= address_i & rw_i;
                        state <= SEND_ADDR;

                    when SEND_ADDR =>
                        sda_o <= shift_reg(bit_cnt);
                        if bit_cnt = 0 then
                            state <= ACK_ADDR;
                        else
                            bit_cnt <= bit_cnt - 1;
                        end if;

                    when ACK_ADDR =>
                        if (shift_reg(0) = '0') then
                            state <= LOAD_DATA;
                        else 
                            ack_error_o <= '1';
                            state <= STOP;
                        end if;

                    when LOAD_DATA =>
                        shift_reg <= data_i;
                        state <= SEND_DATA;

                    when SEND_DATA =>
                        state <= ACK_DATA;

                    when ACK_DATA =>
                        if (shift_reg(0) = '0') then
                            state <= STOP;
                        else
                            ack_error_o <= '1';
                            state <= STOP;
                        end if;

                    when STOP =>
                        sda_o <= '1';
                        scl_o <= '1';
                        state <= DONE;

                    when DONE =>
                        done_o <= '1';
                        state <= IDLE;

                end case;
            end if;
        
        end if;


    end process;

end architecture rtl;