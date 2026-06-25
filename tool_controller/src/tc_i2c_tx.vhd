library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.i2c_pkg.all;

-- ============================================================================
-- Generic I2C Slave Transmitter
-- Source: NXP UM10204 Rev. 7.0
--         https://www.nxp.com/docs/en/user-guide/UM10204.pdf
--
-- Waits for the BU (I2C master) to initiate a read transaction by sending
-- the TC address with R/W='1'. The TC then drives SDA with response bytes
-- while the BU generates SCL. After each byte the BU ACKs (requests another)
-- or NACKs (done).
--
-- This entity does NOT generate SCL — SCL is always owned by the BU master.
--
-- Input handshake:
--   Caller loads frame_data_i and frame_len_i before the BU initiates the
--   read transaction. The entity works through the frame bytes sequentially.
--   When all bytes are sent (or BU NACKs), done_o pulses for 1 clock.
--
-- SDA open-drain:
--   sda_drive_o = '0' means this entity wants to pull SDA low.
--   Instantiator implements: sda_io <= '0' when sda_drive_o='0' else 'Z'
--
-- Generic:
--   I2C_ADDRESS : 7-bit address to match in the read request from BU.
-- ============================================================================

entity tc_i2c_tx is
    generic (
        I2C_ADDRESS : std_logic_vector(6 downto 0) := "1000010"  -- 0x42
    );
    port (
        clk_i        : in  std_logic;
        rst_n_i      : in  std_logic;

        -- I2C bus (pre-synchronised, SCL driven by BU master)
        scl_i        : in  std_logic;
        sda_i        : in  std_logic;   -- read for address match and BU ACK
        sda_drive_o  : out std_logic;   -- '0' = pull SDA low

        -- Frame to transmit when BU requests a read
        frame_data_i : in  frame_t;
        frame_len_i  : in  integer range 0 to 8;

        -- Status
        busy_o       : out std_logic;
        done_o       : out std_logic;  -- pulses 1 clock when transaction ends
        ack_error_o  : out std_logic   -- pulses if BU NACKs unexpectedly early
    );
end entity tc_i2c_tx;

architecture rtl of tc_i2c_tx is

    type state_t is (
        S_IDLE,
        S_ADDR,         -- receive address byte from BU
        S_ADDR_ACK,     -- ACK if address matches with R/W='1'
        S_LOAD,         -- latch next frame byte into shift register
        S_BIT_LO,       -- drive SDA, wait for SCL low
        S_BIT_HI,       -- SCL high — data valid, advance bit
        S_ACK_WAIT_LO,  -- release SDA, wait for SCL to go low (BU ACK slot)
        S_ACK_WAIT_HI,  -- wait for SCL high, sample BU ACK/NACK
        S_DONE,
        S_IGNORE        -- address mismatch or R/W wrong
    );

    signal state_s    : state_t := S_IDLE;
    signal scl_prev_s : std_logic := '1';
    signal sda_prev_s : std_logic := '1';
    signal bit_cnt_s  : integer range 0 to 7 := 0;
    signal byte_idx_s : integer range 0 to 8 := 0;
    signal shift_reg_s : std_logic_vector(7 downto 0) := (others => '0');
    signal addr_reg_s : std_logic_vector(7 downto 0) := (others => '0');

begin

    busy_o <= '0' when state_s = S_IDLE else '1';

    i2c_tx_p : process(clk_i)
        variable scl_rise_v  : std_logic;
        variable scl_fall_v  : std_logic;
        variable start_det_v : std_logic;
        variable stop_det_v  : std_logic;
    begin
        if rising_edge(clk_i) then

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

            if sda_prev_s = '1' and sda_i = '0' and scl_i = '1' then
                start_det_v := '1';
            else
                start_det_v := '0';
            end if;

            if sda_prev_s = '0' and sda_i = '1' and scl_i = '1' then
                stop_det_v := '1';
            else
                stop_det_v := '0';
            end if;

            scl_prev_s <= scl_i;
            sda_prev_s <= sda_i;

            -- Default outputs
            sda_drive_o <= '1';  -- release SDA
            done_o      <= '0';
            ack_error_o <= '0';

            if rst_n_i = '0' then
                state_s    <= S_IDLE;
                bit_cnt_s  <= 0;
                byte_idx_s <= 0;
                shift_reg_s <= (others => '0');
                addr_reg_s  <= (others => '0');

            else
                -- START overrides any state (repeated START)
                if start_det_v = '1' then
                    state_s    <= S_ADDR;
                    bit_cnt_s  <= 0;
                    byte_idx_s <= 0;
                    addr_reg_s <= (others => '0');

                elsif stop_det_v = '1' then
                    state_s <= S_IDLE;

                else
                    case state_s is

                        when S_IDLE =>
                            null;

                        -- -----------------------------------------------------
                        -- Receive address byte from BU.
                        -- Check address(7:1) = I2C_ADDRESS and bit 0 = R/W='1'
                        -- (BU is requesting a read from TC).
                        -- -----------------------------------------------------
                        when S_ADDR =>
                            if scl_rise_v = '1' then
                                addr_reg_s(7 - bit_cnt_s) <= sda_i;
                                if bit_cnt_s = 7 then
                                    bit_cnt_s <= 0;
                                    -- Check address and R/W='1' (read request)
                                    if addr_reg_s(7 downto 1) = I2C_ADDRESS
                                       and sda_i = '1' then
                                        state_s <= S_ADDR_ACK;
                                    else
                                        state_s <= S_IGNORE;
                                    end if;
                                else
                                    bit_cnt_s <= bit_cnt_s + 1;
                                end if;
                            end if;

                        -- -----------------------------------------------------
                        -- ACK the address: drive SDA low, hold through SCL high,
                        -- release on SCL falling edge then load first byte.
                        -- -----------------------------------------------------
                        when S_ADDR_ACK =>
                            sda_drive_o <= '0';
                            bit_cnt_s   <= 0;
                            if scl_fall_v = '1' then
                                state_s <= S_LOAD;
                            end if;

                        -- -----------------------------------------------------
                        -- Load next frame byte into shift register.
                        -- If no more bytes, go to DONE.
                        -- -----------------------------------------------------
                        when S_LOAD =>
                            if byte_idx_s < frame_len_i then
                                shift_reg_s <= frame_data_i(byte_idx_s);
                                byte_idx_s  <= byte_idx_s + 1;
                                bit_cnt_s   <= 0;
                                state_s     <= S_BIT_LO;
                            else
                                state_s <= S_DONE;
                            end if;

                        -- -----------------------------------------------------
                        -- Drive SDA with current MSB while SCL is low.
                        -- Wait for SCL to go low before changing SDA (NXP s3.1).
                        -- -----------------------------------------------------
                        when S_BIT_LO =>
                            -- Drive MSB of shift register onto SDA
                            if shift_reg_s(7) = '0' then
                                sda_drive_o <= '0';  -- pull low
                            else
                                sda_drive_o <= '1';  -- release high
                            end if;
                            if scl_rise_v = '1' then
                                state_s <= S_BIT_HI;
                            end if;

                        -- -----------------------------------------------------
                        -- SCL is high — data valid on bus.
                        -- Advance to next bit on SCL falling edge.
                        -- -----------------------------------------------------
                        when S_BIT_HI =>
                            -- Hold current SDA value while SCL is high
                            if shift_reg_s(7) = '0' then
                                sda_drive_o <= '0';
                            else
                                sda_drive_o <= '1';
                            end if;
                            if scl_fall_v = '1' then
                                if bit_cnt_s = 7 then
                                    -- All 8 bits sent — wait for BU ACK slot
                                    bit_cnt_s <= 0;
                                    state_s   <= S_ACK_WAIT_LO;
                                else
                                    -- Shift next bit and continue
                                    bit_cnt_s   <= bit_cnt_s + 1;
                                    shift_reg_s <= shift_reg_s(6 downto 0) & '0';
                                    state_s     <= S_BIT_LO;
                                end if;
                            end if;

                        -- -----------------------------------------------------
                        -- ACK slot — release SDA so BU can drive it.
                        -- Wait for SCL to go high to sample BU ACK/NACK.
                        -- -----------------------------------------------------
                        when S_ACK_WAIT_LO =>
                            sda_drive_o <= '1';  -- release SDA
                            if scl_rise_v = '1' then
                                state_s <= S_ACK_WAIT_HI;
                            end if;

                        -- -----------------------------------------------------
                        -- SCL high during ACK slot — sample sda_i.
                        -- BU drives SDA='0' for ACK (more bytes wanted).
                        -- BU drives SDA='1' for NACK (done, stop sending).
                        -- -----------------------------------------------------
                        when S_ACK_WAIT_HI =>
                            sda_drive_o <= '1';  -- keep released
                            if scl_fall_v = '1' then
                                if sda_i = '0' then
                                    -- ACK: BU wants another byte
                                    state_s <= S_LOAD;
                                else
                                    -- NACK: BU is done reading
                                    state_s <= S_DONE;
                                end if;
                            end if;

                        when S_DONE =>
                            done_o  <= '1';
                            state_s <= S_IDLE;

                        when S_IGNORE =>
                            null;  -- wait for STOP

                        when others =>
                            state_s <= S_IDLE;

                    end case;
                end if;
            end if;
        end if;
    end process i2c_tx_p;

end architecture rtl;