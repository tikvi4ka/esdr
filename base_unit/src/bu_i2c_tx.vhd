library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- ============================================================================
-- BU I2C Master Transmitter
-- Source: NXP UM10204 I2C-bus specification and user manual Rev. 7.0
--         https://www.nxp.com/docs/en/user-guide/UM10204.pdf
--
-- Implements a single-controller I2C transmitter supporting:
--   START condition       (NXP s3.1.3)
--   7-bit target address  (NXP s3.1.6)
--   ACK/NACK reading      (NXP s3.1.9)
--   Multi-byte data TX    (loops until frame_len_i bytes sent)
--   STOP condition        (NXP s3.1.3)
--
-- Two-FSM architecture (mirrors uart_tx.vhd):
--
--   Frame FSM  — sequences through the frame bytes
--   Bit FSM    — serialises one byte, generates SCL, reads ACK
--
--   Handshake between FSMs:
--     Frame FSM drives byte_req_s='1' + byte_data_s with the byte to send.
--     Bit FSM drives byte_ack_s='1' when the byte + ACK slot are complete.
--     byte_ack_ok_s='1' means target ACKed, '0' means NACK.
--
-- SCL generation:
--   clk_cnt_s counts 0..CLK_DIV-1 for each SCL half-period.
--   tick_s pulses at the end of each half-period.
--   The Bit FSM advances only on tick_s — never on raw clock edges.
--
-- START timing (NXP s3.1.3):
--   SDA falls while SCL is high, held for one half-period. Then SCL falls.
--
-- STOP timing (NXP s3.1.3):
--   SDA low, SCL rises, held for one half-period. Then SDA rises.
--
-- ACK slot (NXP s3.1.9):
--   After bit 7: release SDA ('1'), raise SCL, sample sda_i mid-high, lower SCL.
--   '0' = ACK, '1' = NACK.
--
-- Generic CLK_DIV: SCL half-period in system clocks.
--   Example: 50 MHz / 250 = 100 kHz Standard-mode I2C.
-- ============================================================================

-- Frame type package — defined before the entity so the port can use it.
-- Matches uart_tx.vhd frame_t convention (array 0 to 7).
package i2c_pkg is
    type frame_t is array(0 to 7) of std_logic_vector(7 downto 0);
end package i2c_pkg;

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.i2c_pkg.all;

entity bu_i2c_tx is
    generic (
        CLK_DIV : positive := 250   -- SCL half-period in system clock cycles
    );
    port (
        clk_i        : in  std_logic;
        rst_n_i      : in  std_logic;

        -- I2C bus (open-drain — instantiator adds tristate buffer)
        sda_i        : in  std_logic;
        sda_o        : out std_logic;
        scl_o        : out std_logic;

        -- Target address and direction
        address_i    : in  std_logic_vector(6 downto 0);
        rw_i         : in  std_logic;   -- '0'=write, '1'=read

        -- Frame to transmit
        frame_data_i : in  frame_t;
        frame_len_i  : in  integer range 0 to 8;

        -- Control / status
        start_i      : in  std_logic;
        busy_o       : out std_logic;
        done_o       : out std_logic;
        ack_error_o  : out std_logic
    );
end entity bu_i2c_tx;

architecture rtl of bu_i2c_tx is

    -- -------------------------------------------------------------------------
    -- Frame FSM
    -- Sequences through the address byte then all frame_data_i bytes.
    -- -------------------------------------------------------------------------
    type frame_state_t is (
        F_IDLE,
        F_START,        -- generate START condition
        F_ADDR,         -- send address + R/W byte
        F_LOAD,         -- latch next data byte into byte_data_s
        F_SEND,         -- hand byte to Bit FSM, wait for byte_ack_s
        F_WAIT_ACK,     -- wait for byte_ack_s to fall (bit FSM settling)
        F_NEXT,         -- advance frame byte index
        F_STOP,         -- generate STOP condition
        F_DONE          -- pulse done_o, return to idle
    );

    -- -------------------------------------------------------------------------
    -- Bit FSM
    -- Serialises one byte over I2C with SCL generation.
    -- States cycle through each SCL half-period (one tick_s per state).
    -- -------------------------------------------------------------------------
    type bit_state_t is (
        B_IDLE,
        B_START_HI,     -- SDA falls, SCL stays high  (START setup)
        B_START_LO,     -- SCL falls                  (START hold, ready for bit 0)
        B_BIT_LO,       -- drive SDA, SCL low
        B_BIT_HI,       -- SCL high, data valid
        B_ACK_LO,       -- release SDA, SCL low       (ACK slot setup)
        B_ACK_HI,       -- SCL high, sample sda_i     (ACK slot)
        B_ACK_DONE,     -- SCL low after ACK
        B_STOP_LO,      -- SDA=0, SCL low             (STOP setup)
        B_STOP_HI,      -- SDA=0, SCL rises           (STOP condition part 1)
        B_STOP_SDA,     -- SDA rises while SCL high   (STOP condition complete)
        B_DONE
    );

    signal frame_state_s : frame_state_t := F_IDLE;
    signal bit_state_s   : bit_state_t   := B_IDLE;

    -- SCL half-period counter and tick
    signal clk_cnt_s     : integer range 0 to CLK_DIV - 1 := 0;
    signal tick_s        : std_logic := '0';

    -- Bit counter for the 8 data bits
    signal bit_cnt_s     : integer range 0 to 7 := 0;

    -- Shift register for the byte being transmitted
    signal shift_reg_s   : std_logic_vector(7 downto 0) := (others => '0');

    -- Frame byte index
    signal byte_idx_s    : integer range 0 to 8 := 0;

    -- FSM handshake signals
    signal byte_req_s    : std_logic := '0';   -- Frame FSM: want Bit FSM to send
    signal byte_data_s   : std_logic_vector(7 downto 0) := (others => '0');
    signal byte_ack_s    : std_logic := '0';   -- Bit FSM: byte+ACK complete
    signal byte_ack_ok_s : std_logic := '0';   -- Bit FSM: '1'=ACK, '0'=NACK
    signal do_start_s    : std_logic := '0';   -- Frame FSM: trigger START
    signal do_stop_s     : std_logic := '0';   -- Frame FSM: trigger STOP
    signal start_done_s  : std_logic := '0';   -- Bit FSM: START complete
    signal stop_done_s   : std_logic := '0';   -- Bit FSM: STOP complete

    -- SDA and SCL internal registers
    signal sda_r         : std_logic := '1';
    signal scl_r         : std_logic := '1';

begin

    sda_o  <= sda_r;
    scl_o  <= scl_r;
    busy_o <= '0' when frame_state_s = F_IDLE else '1';

    -- -------------------------------------------------------------------------
    -- SCL half-period counter
    -- tick_s pulses for exactly one clock at the end of each half-period.
    -- The Bit FSM only advances on tick_s.
    -- -------------------------------------------------------------------------
    clk_cnt_p : process(clk_i)
    begin
        if rising_edge(clk_i) then
            if rst_n_i = '0' then
                clk_cnt_s <= 0;
                tick_s    <= '0';
            else
                if clk_cnt_s = CLK_DIV - 1 then
                    clk_cnt_s <= 0;
                    tick_s    <= '1';
                else
                    clk_cnt_s <= clk_cnt_s + 1;
                    tick_s    <= '0';
                end if;
            end if;
        end if;
    end process clk_cnt_p;

    -- -------------------------------------------------------------------------
    -- Frame FSM
    -- Sequences address byte then all frame_data_i bytes.
    -- Talks to Bit FSM via byte_req_s / byte_ack_s handshake.
    -- -------------------------------------------------------------------------
    frame_fsm_p : process(clk_i)
    begin
        if rising_edge(clk_i) then
            if rst_n_i = '0' then
                frame_state_s <= F_IDLE;
                byte_idx_s    <= 0;
                byte_req_s    <= '0';
                do_start_s    <= '0';
                do_stop_s     <= '0';
                done_o        <= '0';
                ack_error_o   <= '0';
                byte_data_s   <= (others => '0');
            else
                done_o      <= '0';
                ack_error_o <= '0';

                case frame_state_s is

                    when F_IDLE =>
                        byte_idx_s <= 0;
                        byte_req_s <= '0';
                        if start_i = '1' then
                            frame_state_s <= F_START;
                        end if;

                    -- Trigger START condition in Bit FSM
                    when F_START =>
                        do_start_s <= '1';
                        if start_done_s = '1' then
                            do_start_s    <= '0';
                            frame_state_s <= F_ADDR;
                        end if;

                    -- Send address byte: address_i & rw_i
                    when F_ADDR =>
                        byte_data_s   <= address_i & rw_i;
                        byte_req_s    <= '1';
                        frame_state_s <= F_SEND;

                    -- Load next data byte from frame array
                    when F_LOAD =>
                        if byte_idx_s < frame_len_i then
                            byte_data_s   <= frame_data_i(byte_idx_s);
                            byte_req_s    <= '1';
                            frame_state_s <= F_SEND;
                        else
                            -- All bytes sent — generate STOP
                            frame_state_s <= F_STOP;
                        end if;

                    -- Wait for Bit FSM to complete the byte + ACK
                    when F_SEND =>
                        if byte_ack_s = '1' then
                            byte_req_s    <= '0';
                            if byte_ack_ok_s = '0' then
                                -- NACK received — abort with STOP
                                ack_error_o   <= '1';
                                frame_state_s <= F_STOP;
                            else
                                frame_state_s <= F_WAIT_ACK;
                            end if;
                        end if;

                    -- Wait for byte_ack_s to fall before moving on
                    when F_WAIT_ACK =>
                        if byte_ack_s = '0' then
                            frame_state_s <= F_NEXT;
                        end if;

                    -- Advance byte index and load next byte
                    when F_NEXT =>
                        byte_idx_s    <= byte_idx_s + 1;
                        frame_state_s <= F_LOAD;

                    -- Trigger STOP condition in Bit FSM
                    when F_STOP =>
                        do_stop_s <= '1';
                        if stop_done_s = '1' then
                            do_stop_s     <= '0';
                            frame_state_s <= F_DONE;
                        end if;

                    when F_DONE =>
                        done_o        <= '1';
                        frame_state_s <= F_IDLE;

                    when others =>
                        frame_state_s <= F_IDLE;

                end case;
            end if;
        end if;
    end process frame_fsm_p;

    -- -------------------------------------------------------------------------
    -- Bit FSM
    -- Serialises one byte (shift_reg_s) MSB first over SDA/SCL.
    -- Advances only on tick_s (one state per SCL half-period).
    -- Reads ACK from sda_i mid-SCL-high in B_ACK_HI.
    -- Also handles START and STOP conditions on do_start_s / do_stop_s.
    -- -------------------------------------------------------------------------
    bit_fsm_p : process(clk_i)
    begin
        if rising_edge(clk_i) then
            if rst_n_i = '0' then
                bit_state_s  <= B_IDLE;
                bit_cnt_s    <= 0;
                shift_reg_s  <= (others => '0');
                sda_r        <= '1';
                scl_r        <= '1';
                byte_ack_s   <= '0';
                byte_ack_ok_s <= '0';
                start_done_s <= '0';
                stop_done_s  <= '0';
            else
                -- Default: clear single-cycle pulse outputs
                byte_ack_s   <= '0';
                start_done_s <= '0';
                stop_done_s  <= '0';

                if tick_s = '1' then
                    case bit_state_s is

                        when B_IDLE =>
                            sda_r <= '1';
                            scl_r <= '1';
                            if do_start_s = '1' then
                                -- Bus free — begin START condition
                                bit_state_s <= B_START_HI;
                            elsif do_stop_s = '1' then
                                -- STOP requested by Frame FSM
                                sda_r       <= '0';
                                scl_r       <= '0';
                                bit_state_s <= B_STOP_LO;
                            elsif byte_req_s = '1' then
                                -- Byte to send — load shift register
                                shift_reg_s <= byte_data_s;
                                bit_cnt_s   <= 0;
                                bit_state_s <= B_BIT_LO;
                            end if;

                        -- -------------------------------------------------------
                        -- START condition (NXP s3.1.3):
                        -- SCL already high. SDA falls in B_START_HI.
                        -- SCL falls in B_START_LO.
                        -- -------------------------------------------------------
                        when B_START_HI =>
                            sda_r       <= '0';   -- SDA falls while SCL high
                            scl_r       <= '1';
                            bit_state_s <= B_START_LO;

                        when B_START_LO =>
                            sda_r        <= '0';
                            scl_r        <= '0';   -- SCL falls — START complete
                            start_done_s <= '1';   -- tell Frame FSM
                            bit_state_s  <= B_IDLE;

                        -- -------------------------------------------------------
                        -- Bit transmission:
                        -- B_BIT_LO: drive SDA, hold SCL low
                        -- B_BIT_HI: raise SCL, data valid
                        -- Repeat for all 8 bits then go to ACK slot.
                        -- -------------------------------------------------------
                        when B_BIT_LO =>
                            sda_r       <= shift_reg_s(7);   -- MSB first
                            scl_r       <= '0';
                            bit_state_s <= B_BIT_HI;

                        when B_BIT_HI =>
                            scl_r <= '1';   -- raise SCL, SDA valid
                            if bit_cnt_s = 7 then
                                -- Last bit done — move to ACK slot
                                bit_cnt_s   <= 0;
                                bit_state_s <= B_ACK_LO;
                            else
                                -- Shift next bit and continue
                                bit_cnt_s   <= bit_cnt_s + 1;
                                shift_reg_s <= shift_reg_s(6 downto 0) & '0';
                                bit_state_s <= B_BIT_LO;
                            end if;

                        -- -------------------------------------------------------
                        -- ACK slot (NXP s3.1.9):
                        -- B_ACK_LO: release SDA, SCL low
                        -- B_ACK_HI: SCL high, sample sda_i mid-high
                        -- B_ACK_DONE: SCL falls, signal Frame FSM
                        -- -------------------------------------------------------
                        when B_ACK_LO =>
                            sda_r       <= '1';   -- release SDA for target
                            scl_r       <= '0';
                            bit_state_s <= B_ACK_HI;

                        when B_ACK_HI =>
                            scl_r <= '1';
                            -- Sample ACK: target pulls SDA low for ACK
                            if sda_i = '0' then
                                byte_ack_ok_s <= '1';   -- ACK
                            else
                                byte_ack_ok_s <= '0';   -- NACK
                            end if;
                            bit_state_s <= B_ACK_DONE;

                        when B_ACK_DONE =>
                            scl_r      <= '0';
                            byte_ack_s <= '1';   -- tell Frame FSM byte is done
                            bit_state_s <= B_IDLE;

                        -- -------------------------------------------------------
                        -- STOP condition (NXP s3.1.3):
                        -- B_STOP_LO:  SDA low, SCL low
                        -- B_STOP_HI:  SCL rises, SDA still low
                        -- B_STOP_SDA: SDA rises while SCL high — STOP
                        -- -------------------------------------------------------
                        when B_STOP_LO =>
                            sda_r       <= '0';
                            scl_r       <= '0';
                            bit_state_s <= B_STOP_HI;

                        when B_STOP_HI =>
                            sda_r       <= '0';
                            scl_r       <= '1';   -- SCL rises first
                            bit_state_s <= B_STOP_SDA;

                        when B_STOP_SDA =>
                            sda_r       <= '1';   -- SDA rises while SCL high
                            scl_r       <= '1';
                            stop_done_s <= '1';   -- tell Frame FSM
                            bit_state_s <= B_IDLE;

                        when B_DONE =>
                            bit_state_s <= B_IDLE;

                        when others =>
                            bit_state_s <= B_IDLE;

                    end case;
                end if;

            end if;
        end if;
    end process bit_fsm_p;

end architecture rtl;