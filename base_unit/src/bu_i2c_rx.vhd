library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.i2c_pkg.all;

-- ============================================================================
-- BU I2C Master Receiver
-- Source: NXP UM10204 Rev. 7.0
--         https://www.nxp.com/docs/en/user-guide/UM10204.pdf
--
-- The BU initiates a read transaction by sending the TC address with R/W='1'.
-- The BU then generates SCL while the TC drives SDA with response bytes.
-- The BU ACKs after each byte to request more, or NACKs the last byte.
--
-- Two-FSM architecture (mirrors bu_i2c_tx):
--   Frame FSM  — decides how many bytes to read, when to NACK and STOP
--   Bit FSM    — generates SCL, releases SDA, samples incoming bits
--
-- Generic:
--   CLK_DIV     : SCL half-period in system clock cycles (same as bu_i2c_tx)
--   MAX_BYTES   : maximum bytes to receive (default 8)
--
-- Output handshake (identical to uart_rx / tc_i2c_rx):
--   rx_valid_o pulses for 1 clock per received byte.
--   rx_data_o holds the byte until next pulse.
--   done_o pulses when STOP condition is complete.
-- ============================================================================

entity bu_i2c_rx is
    generic (
        CLK_DIV   : positive := 250;
        MAX_BYTES : positive := 8
    );
    port (
        clk_i      : in  std_logic;
        rst_n_i    : in  std_logic;

        -- I2C bus
        sda_i      : in  std_logic;
        sda_o      : out std_logic;
        scl_o      : out std_logic;

        -- Target address (R/W is always '1' — this is a read)
        address_i  : in  std_logic_vector(6 downto 0);

        -- How many bytes to read before sending NACK + STOP
        read_len_i : in  integer range 1 to MAX_BYTES;

        -- Start the read transaction
        start_i    : in  std_logic;

        -- Received byte stream
        rx_data_o  : out std_logic_vector(7 downto 0);
        rx_valid_o : out std_logic;

        -- Status
        busy_o     : out std_logic;
        done_o     : out std_logic;
        ack_error_o : out std_logic  -- pulses if TC NACKs the address
    );
end entity bu_i2c_rx;

architecture rtl of bu_i2c_rx is

    -- -------------------------------------------------------------------------
    -- Frame FSM — manages the read sequence
    -- -------------------------------------------------------------------------
    type frame_state_t is (
        F_IDLE,
        F_START,        -- generate START condition
        F_ADDR,         -- send address + R/W='1'
        F_WAIT_ADDR_ACK, -- wait for TC to ACK address
        F_READ_BYTE,    -- receive one byte from TC
        F_ACK_BYTE,     -- send ACK to TC (more bytes wanted)
        F_NACK_BYTE,    -- send NACK to TC (last byte)
        F_STOP,         -- generate STOP condition
        F_DONE
    );

    -- -------------------------------------------------------------------------
    -- Bit FSM — generates SCL and handles one bit at a time
    -- -------------------------------------------------------------------------
    type bit_state_t is (
        B_IDLE,
        B_START_HI,     -- SDA falls, SCL high (START setup)
        B_START_LO,     -- SCL falls (START hold)
        B_BIT_LO,       -- drive SDA or release, SCL low
        B_BIT_HI,       -- SCL high, data valid
        B_ACK_TX_LO,    -- drive ACK/NACK onto SDA, SCL low
        B_ACK_TX_HI,    -- SCL high, ACK/NACK valid
        B_ACK_TX_DONE,  -- SCL falls after transmitted ACK
        B_ACK_RX_LO,    -- release SDA, SCL low (wait for TC ACK)
        B_ACK_RX_HI,    -- SCL high, sample TC ACK/NACK
        B_ACK_RX_DONE,  -- SCL falls after received ACK
        B_STOP_LO,      -- SDA=0, SCL low
        B_STOP_HI,      -- SCL rises
        B_STOP_SDA,     -- SDA rises while SCL high (STOP)
        B_DONE
    );

    signal frame_state_s : frame_state_t := F_IDLE;
    signal bit_state_s   : bit_state_t   := B_IDLE;

    -- SCL counter and tick
    signal clk_cnt_s     : integer range 0 to CLK_DIV - 1 := 0;
    signal tick_s        : std_logic := '0';

    -- Bit counter and shift register
    signal bit_cnt_s     : integer range 0 to 7 := 0;
    signal byte_cnt_s    : integer range 0 to MAX_BYTES := 0;
    signal shift_reg_s   : std_logic_vector(7 downto 0) := (others => '0');

    -- SDA/SCL registers
    signal sda_r         : std_logic := '1';
    signal scl_r         : std_logic := '1';

    -- FSM handshake
    signal do_start_s    : std_logic := '0';
    signal do_stop_s     : std_logic := '0';
    signal do_send_bit_s : std_logic := '0';  -- Frame FSM: send one bit
    signal send_bit_val_s : std_logic := '0'; -- bit value to send
    signal do_recv_bit_s : std_logic := '0';  -- Frame FSM: receive one bit
    signal do_ack_tx_s   : std_logic := '0';  -- Frame FSM: transmit ACK/NACK
    signal ack_tx_val_s  : std_logic := '0';  -- '0'=ACK '1'=NACK
    signal do_ack_rx_s   : std_logic := '0';  -- Frame FSM: receive TC ACK

    signal bit_done_s    : std_logic := '0';  -- Bit FSM: bit complete
    signal bit_val_s     : std_logic := '0';  -- Bit FSM: sampled bit
    signal ack_rx_done_s : std_logic := '0';  -- Bit FSM: TC ACK slot done
    signal ack_rx_ok_s   : std_logic := '0';  -- Bit FSM: TC ACKed='1'
    signal start_done_s  : std_logic := '0';
    signal stop_done_s   : std_logic := '0';
    signal ack_tx_done_s : std_logic := '0';

begin

    sda_o  <= sda_r;
    scl_o  <= scl_r;
    busy_o <= '0' when frame_state_s = F_IDLE else '1';

    -- -------------------------------------------------------------------------
    -- SCL half-period counter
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
    -- -------------------------------------------------------------------------
    frame_fsm_p : process(clk_i)
        variable addr_byte_v : std_logic_vector(7 downto 0);
    begin
        if rising_edge(clk_i) then
            if rst_n_i = '0' then
                frame_state_s <= F_IDLE;
                byte_cnt_s    <= 0;
                bit_cnt_s     <= 0;
                shift_reg_s   <= (others => '0');
                rx_valid_o    <= '0';
                rx_data_o     <= (others => '0');
                done_o        <= '0';
                ack_error_o   <= '0';
                do_start_s    <= '0';
                do_stop_s     <= '0';
                do_send_bit_s <= '0';
                do_recv_bit_s <= '0';
                do_ack_tx_s   <= '0';
                do_ack_rx_s   <= '0';
            else
                rx_valid_o  <= '0';
                done_o      <= '0';
                ack_error_o <= '0';
                do_start_s  <= '0';
                do_stop_s   <= '0';

                case frame_state_s is

                    when F_IDLE =>
                        byte_cnt_s    <= 0;
                        bit_cnt_s     <= 0;
                        do_send_bit_s <= '0';
                        do_recv_bit_s <= '0';
                        do_ack_tx_s   <= '0';
                        do_ack_rx_s   <= '0';
                        if start_i = '1' then
                            frame_state_s <= F_START;
                        end if;

                    -- Trigger START in Bit FSM
                    when F_START =>
                        do_start_s <= '1';
                        if start_done_s = '1' then
                            do_start_s    <= '0';
                            bit_cnt_s     <= 7;
                            -- Build address byte: address_i & '1' (read)
                            shift_reg_s   <= address_i & '1';
                            frame_state_s <= F_ADDR;
                        end if;

                    -- Send address byte MSB first, then wait for TC ACK
                    when F_ADDR =>
                        send_bit_val_s <= shift_reg_s(7);
                        do_send_bit_s  <= '1';
                        if bit_done_s = '1' then
                            do_send_bit_s <= '0';
                            shift_reg_s   <= shift_reg_s(6 downto 0) & '0';
                            if bit_cnt_s = 0 then
                                -- All 8 bits sent — wait for TC ACK
                                do_ack_rx_s   <= '1';
                                frame_state_s <= F_WAIT_ADDR_ACK;
                            else
                                bit_cnt_s <= bit_cnt_s - 1;
                            end if;
                        end if;

                    when F_WAIT_ADDR_ACK =>
                        if ack_rx_done_s = '1' then
                            do_ack_rx_s <= '0';
                            if ack_rx_ok_s = '1' then
                                -- TC ACKed — start reading bytes
                                bit_cnt_s     <= 7;
                                shift_reg_s   <= (others => '0');
                                frame_state_s <= F_READ_BYTE;
                            else
                                -- TC NACKed address — abort
                                ack_error_o   <= '1';
                                frame_state_s <= F_STOP;
                            end if;
                        end if;

                    -- Receive one byte bit by bit
                    when F_READ_BYTE =>
                        do_recv_bit_s <= '1';
                        if bit_done_s = '1' then
                            do_recv_bit_s               <= '0';
                            shift_reg_s(bit_cnt_s)      <= bit_val_s;
                            if bit_cnt_s = 0 then
                                -- Full byte received
                                rx_data_o  <= shift_reg_s(7 downto 1) & bit_val_s;
                                rx_valid_o <= '1';
                                byte_cnt_s <= byte_cnt_s + 1;
                                bit_cnt_s  <= 7;
                                if byte_cnt_s + 1 = read_len_i then
                                    -- Last byte — send NACK to stop TC
                                    ack_tx_val_s  <= '1';
                                    do_ack_tx_s   <= '1';
                                    frame_state_s <= F_NACK_BYTE;
                                else
                                    -- More bytes wanted — send ACK
                                    ack_tx_val_s  <= '0';
                                    do_ack_tx_s   <= '1';
                                    frame_state_s <= F_ACK_BYTE;
                                end if;
                            else
                                bit_cnt_s <= bit_cnt_s - 1;
                            end if;
                        end if;

                    when F_ACK_BYTE =>
                        if ack_tx_done_s = '1' then
                            do_ack_tx_s   <= '0';
                            shift_reg_s   <= (others => '0');
                            frame_state_s <= F_READ_BYTE;
                        end if;

                    when F_NACK_BYTE =>
                        if ack_tx_done_s = '1' then
                            do_ack_tx_s   <= '0';
                            frame_state_s <= F_STOP;
                        end if;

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
    -- Bit FSM — generates SCL and handles SDA for each bit/condition
    -- -------------------------------------------------------------------------
    bit_fsm_p : process(clk_i)
    begin
        if rising_edge(clk_i) then
            if rst_n_i = '0' then
                bit_state_s  <= B_IDLE;
                sda_r        <= '1';
                scl_r        <= '1';
                bit_done_s   <= '0';
                bit_val_s    <= '0';
                ack_rx_done_s <= '0';
                ack_rx_ok_s  <= '0';
                ack_tx_done_s <= '0';
                start_done_s <= '0';
                stop_done_s  <= '0';
            else
                bit_done_s    <= '0';
                ack_rx_done_s <= '0';
                ack_tx_done_s <= '0';
                start_done_s  <= '0';
                stop_done_s   <= '0';

                if tick_s = '1' then
                    case bit_state_s is

                        when B_IDLE =>
                            sda_r <= '1';
                            scl_r <= '1';
                            if do_start_s = '1' then
                                bit_state_s <= B_START_HI;
                            elsif do_stop_s = '1' then
                                sda_r       <= '0';
                                scl_r       <= '0';
                                bit_state_s <= B_STOP_LO;
                            elsif do_send_bit_s = '1' then
                                sda_r       <= send_bit_val_s;
                                scl_r       <= '0';
                                bit_state_s <= B_BIT_LO;
                            elsif do_recv_bit_s = '1' then
                                sda_r       <= '1';  -- release SDA for TC
                                scl_r       <= '0';
                                bit_state_s <= B_BIT_LO;
                            elsif do_ack_tx_s = '1' then
                                -- Drive ACK or NACK onto SDA
                                if ack_tx_val_s = '0' then
                                    sda_r <= '0';  -- ACK
                                else
                                    sda_r <= '1';  -- NACK
                                end if;
                                scl_r       <= '0';
                                bit_state_s <= B_ACK_TX_LO;
                            elsif do_ack_rx_s = '1' then
                                sda_r       <= '1';  -- release for TC
                                scl_r       <= '0';
                                bit_state_s <= B_ACK_RX_LO;
                            end if;

                        -- START condition (NXP s3.1.3)
                        when B_START_HI =>
                            sda_r       <= '0';   -- SDA falls while SCL high
                            scl_r       <= '1';
                            bit_state_s <= B_START_LO;

                        when B_START_LO =>
                            sda_r        <= '0';
                            scl_r        <= '0';
                            start_done_s <= '1';
                            bit_state_s  <= B_IDLE;

                        -- Transmit one bit (used for address byte)
                        when B_BIT_LO =>
                            if do_recv_bit_s = '1' then
                                sda_r <= '1';  -- released for TC to drive
                            else
                                sda_r <= send_bit_val_s;
                            end if;
                            scl_r       <= '1';   -- SCL rises
                            bit_state_s <= B_BIT_HI;

                        when B_BIT_HI =>
                            scl_r <= '0';  -- SCL falls
                            if do_recv_bit_s = '1' then
                                bit_val_s <= sda_i;  -- sample incoming bit
                            end if;
                            bit_done_s  <= '1';
                            bit_state_s <= B_IDLE;

                        -- Transmit ACK or NACK (BU → TC after receiving a byte)
                        when B_ACK_TX_LO =>
                            if ack_tx_val_s = '0' then
                                sda_r <= '0';
                            else
                                sda_r <= '1';
                            end if;
                            scl_r       <= '1';
                            bit_state_s <= B_ACK_TX_HI;

                        when B_ACK_TX_HI =>
                            scl_r       <= '0';
                            bit_state_s <= B_ACK_TX_DONE;

                        when B_ACK_TX_DONE =>
                            ack_tx_done_s <= '1';
                            bit_state_s   <= B_IDLE;

                        -- Receive ACK from TC (after sending address byte)
                        when B_ACK_RX_LO =>
                            sda_r       <= '1';   -- release SDA
                            scl_r       <= '1';   -- SCL rises
                            bit_state_s <= B_ACK_RX_HI;

                        when B_ACK_RX_HI =>
                            -- Sample TC ACK mid-SCL-high
                            if sda_i = '0' then
                                ack_rx_ok_s <= '1';   -- TC ACKed
                            else
                                ack_rx_ok_s <= '0';   -- TC NACKed
                            end if;
                            scl_r       <= '0';
                            bit_state_s <= B_ACK_RX_DONE;

                        when B_ACK_RX_DONE =>
                            ack_rx_done_s <= '1';
                            bit_state_s   <= B_IDLE;

                        -- STOP condition (NXP s3.1.3)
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
                            stop_done_s <= '1';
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