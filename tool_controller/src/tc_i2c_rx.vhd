library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- ============================================================================
-- Generic I2C Slave Receiver
-- Source: NXP UM10204 Rev. 7.0
--         https://www.nxp.com/docs/en/user-guide/UM10204.pdf
--
-- Detects START/STOP conditions, matches 7-bit address, receives data bytes
-- and outputs them one at a time via rx_valid_o / rx_data_o handshake.
-- Drives ACK after each matched address and data byte.
--
-- Generic:
--   I2C_ADDRESS : 7-bit slave address, default 0x42
--
-- Output handshake (identical to uart_rx.vhd):
--   rx_valid_o pulses high for exactly 1 clock when a byte is ready.
--   rx_data_o holds the byte until the next valid pulse.
--
-- SDA open-drain:
--   sda_drive_o = '0' means this entity wants to pull SDA low.
--   Instantiator implements: sda_io <= '0' when sda_drive_o='0' else 'Z'
--
-- SCL and SDA must be synchronised to clk_i by a 2-FF synchroniser
-- in the instantiating entity before arriving here.
-- ============================================================================

entity tc_i2c_rx is
    generic (
        I2C_ADDRESS : std_logic_vector(6 downto 0) := "1000010"  -- 0x42
    );
    port (
        clk_i       : in  std_logic;
        rst_n_i     : in  std_logic;

        -- I2C bus (pre-synchronised)
        scl_i       : in  std_logic;
        sda_i       : in  std_logic;

        -- SDA open-drain drive
        sda_drive_o : out std_logic;  -- '0' = pull SDA low (ACK)

        -- Byte stream output
        rx_data_o   : out std_logic_vector(7 downto 0);
        rx_valid_o  : out std_logic;

        -- Status
        busy_o      : out std_logic;
        error_o     : out std_logic   -- pulses on address mismatch
    );
end entity tc_i2c_rx;

architecture rtl of tc_i2c_rx is

    type state_t is (
        S_IDLE,
        S_ADDR,
        S_ADDR_ACK,
        S_DATA,
        S_DATA_ACK,
        S_IGNORE
    );

    signal state_s     : state_t := S_IDLE;
    signal scl_prev_s  : std_logic := '1';
    signal sda_prev_s  : std_logic := '1';
    signal bit_cnt_s   : integer range 0 to 7 := 0;
    signal addr_reg_s  : std_logic_vector(7 downto 0) := (others => '0');
    signal data_reg_s  : std_logic_vector(7 downto 0) := (others => '0');

begin

    busy_o <= '0' when state_s = S_IDLE else '1';

    i2c_rx_p : process(clk_i)
        variable scl_rise_v  : std_logic;
        variable scl_fall_v  : std_logic;
        variable start_det_v : std_logic;
        variable stop_det_v  : std_logic;
    begin
        if rising_edge(clk_i) then

            -- Edge and condition detection (if/else — VHDL-93 compatible)
            if scl_prev_s = '0' and scl_i = '1' then
                scl_rise_v := '1';
            else
                scl_rise_v := '0';
            end if;

            if scl_prev_s = '1' and scl_i = '0' then
                scl_fall_v := '1';
            else
                scl_fall_v := '0';
            end if;

            -- START: SDA falls while SCL high (NXP s3.1.3)
            if sda_prev_s = '1' and sda_i = '0' and scl_i = '1' then
                start_det_v := '1';
            else
                start_det_v := '0';
            end if;

            -- STOP: SDA rises while SCL high (NXP s3.1.3)
            if sda_prev_s = '0' and sda_i = '1' and scl_i = '1' then
                stop_det_v := '1';
            else
                stop_det_v := '0';
            end if;

            -- Update history registers after computing detects
            scl_prev_s <= scl_i;
            sda_prev_s <= sda_i;

            -- Default pulse outputs
            rx_valid_o  <= '0';
            error_o     <= '0';
            sda_drive_o <= '1';  -- release SDA by default

            if rst_n_i = '0' then
                state_s    <= S_IDLE;
                bit_cnt_s  <= 0;
                addr_reg_s <= (others => '0');
                data_reg_s <= (others => '0');
                rx_data_o  <= (others => '0');

            else
                -- START overrides any state (handles repeated START)
                if start_det_v = '1' then
                    state_s    <= S_ADDR;
                    bit_cnt_s  <= 0;
                    addr_reg_s <= (others => '0');
                    data_reg_s <= (others => '0');

                elsif stop_det_v = '1' then
                    state_s   <= S_IDLE;
                    bit_cnt_s <= 0;

                else
                    case state_s is

                        when S_IDLE =>
                            null;

                        -- -----------------------------------------------------
                        -- Sample 8 bits MSB first into addr_reg_s.
                        -- addr_reg_s(7) = first bit = MSB of address.
                        -- addr_reg_s(0) = last bit  = R/W flag.
                        -- Use sda_i directly for R/W check (signal not yet
                        -- updated when bit_cnt_s = 7).
                        -- -----------------------------------------------------
                        when S_ADDR =>
                            if scl_rise_v = '1' then
                                addr_reg_s(7 - bit_cnt_s) <= sda_i;
                                if bit_cnt_s = 7 then
                                    bit_cnt_s <= 0;
                                    if addr_reg_s(7 downto 1) = I2C_ADDRESS
                                       and sda_i = '0' then
                                        state_s <= S_ADDR_ACK;
                                    else
                                        error_o <= '1';
                                        state_s <= S_IGNORE;
                                    end if;
                                else
                                    bit_cnt_s <= bit_cnt_s + 1;
                                end if;
                            end if;

                        -- -----------------------------------------------------
                        -- Drive SDA low every cycle in this state (ACK).
                        -- Hold bit_cnt at 0 throughout so S_DATA always
                        -- starts with a clean counter.
                        -- Transition to S_DATA on SCL falling edge.
                        -- -----------------------------------------------------
                        when S_ADDR_ACK =>
                            sda_drive_o <= '0';
                            bit_cnt_s   <= 0;
                            if scl_fall_v = '1' then
                                state_s    <= S_DATA;
                                data_reg_s <= (others => '0');
                            end if;

                        -- -----------------------------------------------------
                        -- Sample 8 bits MSB first into data_reg_s.
                        -- Direct bit indexing avoids stale register content.
                        -- -----------------------------------------------------
                        when S_DATA =>
                            if scl_rise_v = '1' then
                                data_reg_s(7 - bit_cnt_s) <= sda_i;
                                if bit_cnt_s = 7 then
                                    bit_cnt_s <= 0;
                                    state_s   <= S_DATA_ACK;
                                else
                                    bit_cnt_s <= bit_cnt_s + 1;
                                end if;
                            end if;

                        -- -----------------------------------------------------
                        -- Drive SDA low (ACK). Hold bit_cnt at 0.
                        -- Output completed byte on SCL falling edge.
                        -- Return to S_DATA for next byte in transaction.
                        -- -----------------------------------------------------
                        when S_DATA_ACK =>
                            sda_drive_o <= '0';
                            bit_cnt_s   <= 0;
                            if scl_fall_v = '1' then
                                rx_data_o  <= data_reg_s;
                                rx_valid_o <= '1';
                                state_s    <= S_DATA;
                                data_reg_s <= (others => '0');
                            end if;

                        -- Address mismatch — ignore all bits until STOP
                        when S_IGNORE =>
                            null;

                        when others =>
                            state_s <= S_IDLE;

                    end case;
                end if;
            end if;
        end if;
    end process i2c_rx_p;

end architecture rtl;