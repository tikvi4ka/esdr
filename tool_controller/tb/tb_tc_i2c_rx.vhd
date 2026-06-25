library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- ============================================================================
-- Testbench: tc_i2c_rx
--
-- Tests:
--   TC1 — Normal transaction: correct address, two data bytes
--   TC2 — Address mismatch: wrong address, error_o should pulse, no rx_valid
--   TC3 — Reset mid-transaction: rst_i during data phase returns to IDLE
--   TC4 — Repeated START: new START mid-transaction restarts address phase
--
-- I2C timing: SCL period = 20 clk cycles (500 kHz at 10 MHz clk).
-- The testbench acts as the I2C master, driving SCL and SDA directly.
-- SDA is driven by the TB; sda_drive_o from the DUT signals when the
-- slave is pulling SDA low (ACK). In simulation we just observe it.
--
-- Device address: 0x42 = "1000010" (default generic).
-- ============================================================================

entity tb_tc_i2c_rx is
end entity tb_tc_i2c_rx;

architecture sim of tb_tc_i2c_rx is

    -- -------------------------------------------------------------------------
    -- DUT interface
    -- -------------------------------------------------------------------------
    signal clk_i       : std_logic := '0';
    signal rst_n_i     : std_logic := '1';  -- active-low
    signal scl_i       : std_logic := '1';
    signal sda_i       : std_logic := '1';
    signal sda_drive_o : std_logic;
    signal rx_data_o   : std_logic_vector(7 downto 0);
    signal rx_valid_o  : std_logic;
    signal busy_o      : std_logic;
    signal error_o     : std_logic;

    -- -------------------------------------------------------------------------
    -- Timing constants
    -- -------------------------------------------------------------------------
    constant C_CLK_PERIOD  : time := 100 ns;   -- 10 MHz system clock
    constant C_SCL_HALF    : time := 1000 ns;  -- SCL half-period (500 kHz I2C)

    -- -------------------------------------------------------------------------
    -- I2C master helper procedures
    -- All procedures drive scl_i and sda_i and wait for the correct timing.
    -- -------------------------------------------------------------------------

    -- Send I2C START condition: SDA falls while SCL is high
    procedure i2c_start (
        signal scl : out std_logic;
        signal sda : out std_logic
    ) is
    begin
        sda <= '1';
        scl <= '1';
        wait for C_SCL_HALF;
        sda <= '0';          -- SDA falls while SCL high = START
        wait for C_SCL_HALF;
        scl <= '0';          -- bring SCL low ready for first bit
        wait for C_SCL_HALF;
    end procedure;

    -- Send I2C STOP condition: SDA rises while SCL is high
    procedure i2c_stop (
        signal scl : out std_logic;
        signal sda : out std_logic
    ) is
    begin
        sda <= '0';
        scl <= '1';
        wait for C_SCL_HALF;
        sda <= '1';          -- SDA rises while SCL high = STOP
        wait for C_SCL_HALF;
    end procedure;

    -- Send one bit on SDA, clock it with one SCL pulse
    procedure i2c_send_bit (
        signal scl  : out std_logic;
        signal sda  : out std_logic;
        constant b  : in  std_logic
    ) is
    begin
        sda <= b;
        wait for C_SCL_HALF;
        scl <= '1';
        wait for C_SCL_HALF;
        scl <= '0';
        wait for C_SCL_HALF;
    end procedure;

    -- Read the ACK slot: release SDA, clock SCL, observe sda_drive_o
    -- Returns true if the slave is ACKing (sda_drive_o = '0')
    procedure i2c_read_ack (
        signal scl         : out std_logic;
        signal sda         : out std_logic;
        signal sda_drive   : in  std_logic;
        variable ack_seen  : out boolean
    ) is
    begin
        sda <= '1';           -- release SDA so slave can drive it
        wait for C_SCL_HALF;
        scl <= '1';
        wait for C_SCL_HALF / 2;
        ack_seen := (sda_drive = '0');   -- sample mid-high of SCL
        wait for C_SCL_HALF / 2;
        scl <= '0';
        wait for C_SCL_HALF;
    end procedure;

    -- Send a full byte MSB first, then read the ACK slot
    procedure i2c_send_byte (
        signal scl        : out std_logic;
        signal sda        : out std_logic;
        signal sda_drive  : in  std_logic;
        constant data     : in  std_logic_vector(7 downto 0);
        variable ack_seen : out boolean
    ) is
    begin
        for i in 7 downto 0 loop
            i2c_send_bit(scl, sda, data(i));
        end loop;
        i2c_read_ack(scl, sda, sda_drive, ack_seen);
    end procedure;

begin

    -- -------------------------------------------------------------------------
    -- DUT instantiation
    -- -------------------------------------------------------------------------
    dut : entity work.tc_i2c_rx
        generic map (
            I2C_ADDRESS => "1000010"   -- 0x42
        )
        port map (
            clk_i       => clk_i,
            rst_n_i     => rst_n_i,
            scl_i       => scl_i,
            sda_i       => sda_i,
            sda_drive_o => sda_drive_o,
            rx_data_o   => rx_data_o,
            rx_valid_o  => rx_validlibrary ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- ============================================================================
-- Testbench: tc_i2c_rx (sketch implementation)
--
-- The sketch samples SDA on every rising clock edge — no SCL involvement.
-- Each bit must be held stable for exactly 8 clock cycles.
-- The master (this TB) sends bytes by holding each bit for 8 clocks.
--
-- Frame format: [SOF 0xAA] [LENGTH] [CMD] [PAYLOAD...] [CRC]
--
-- Tests:
--   TC1 — Single payload frame: SOF + LENGTH=1 + CMD=0x10 + PAYLOAD=0x42 + CRC
--   TC2 — Two payload frame:    SOF + LENGTH=2 + CMD=0x20 + P1=0x01 + P2=0x02 + CRC
--   TC3 — Invalid LENGTH byte:  SOF + LENGTH=0x05 -> decoder returns to WAIT_SOF
--   TC4 — Reset mid-frame:      rst_n_i asserted during frame, decoder resets
-- ============================================================================

entity tb_tc_i2c_rx is
end entity tb_tc_i2c_rx;

architecture testbench of tb_tc_i2c_rx is

    -- -------------------------------------------------------------------------
    -- DUT signals
    -- -------------------------------------------------------------------------
    signal clk_i        : std_logic := '0';
    signal rst_n_i      : std_logic := '0';
    signal sda_i        : std_logic := '1';
    signal scl_i        : std_logic := '1';
    signal cmd_o        : std_logic_vector(7 downto 0);
    signal payload1_o   : std_logic_vector(7 downto 0);
    signal payload2_o   : std_logic_vector(7 downto 0);
    signal crc_o        : std_logic_vector(7 downto 0);
    signal byte_ready_o : std_logic;

    constant C_CLK_PERIOD : time := 100 ns;   -- 10 MHz

    -- -------------------------------------------------------------------------
    -- Send one byte by holding each bit for 8 clock cycles (MSB first)
    -- The sketch shifts in sda_i every clock, so after 8 clocks the byte
    -- is complete and byte_ready pulses.
    -- -------------------------------------------------------------------------
    procedure send_byte (
        constant data   : in  std_logic_vector(7 downto 0);
        signal   sda    : out std_logic
    ) is
    begin
        for i in 7 downto 0 loop
            sda <= data(i);
            wait for C_CLK_PERIOD * 8;
        end loop;
    end procedure;

begin

    -- -------------------------------------------------------------------------
    -- DUT
    -- -------------------------------------------------------------------------
    dut : entity work.tc_i2c_rx
        port map (
            clk_i        => clk_i,
            rst_n_i      => rst_n_i,
            sda_i        => sda_i,
            scl_i        => scl_i,
            cmd_o        => cmd_o,
            payload1_o   => payload1_o,
            payload2_o   => payload2_o,
            crc_o        => crc_o,
            byte_ready_o => byte_ready_o
        );

    -- -------------------------------------------------------------------------
    -- Clock
    -- -------------------------------------------------------------------------
    clk_i <= not clk_i after C_CLK_PERIOD / 2;

    -- -------------------------------------------------------------------------
    -- Stimulus
    -- -------------------------------------------------------------------------
    stim_p : process
    begin

        -- Reset
        rst_n_i <= '0';
        sda_i   <= '1';
        wait for C_CLK_PERIOD * 5;
        rst_n_i <= '1';
        wait for C_CLK_PERIOD * 2;

        -- =====================================================================
        -- TC1: Single payload frame
        --   SOF=0xAA, LENGTH=0x01, CMD=0x10, PAYLOAD=0x42, CRC=0xFF
        --   LENGTH=1 means 1 payload byte -> WAIT_PAYLOAD1 then WAIT_CRC
        --   After CRC byte: cmd_o=0x10, payload1_o=0x42, crc_o=0xFF
        -- =====================================================================
        report "TC1: Single payload frame";

        send_byte(x"AA", sda_i);   -- SOF
        send_byte(x"01", sda_i);   -- LENGTH = 1
        send_byte(x"10", sda_i);   -- CMD = MOTOR_SET_SPEED
        send_byte(x"42", sda_i);   -- PAYLOAD1
        send_byte(x"FF", sda_i);   -- CRC

        -- After CRC byte is received byte_ready pulses and rx_state->WAIT_SOF
        -- Give one extra byte time for signals to settle
        wait for C_CLK_PERIOD * 8;

        assert cmd_o = x"10"
            report "TC1 FAIL: cmd_o expected 0x10, got " & integer'image(to_integer(unsigned(cmd_o)))
            severity error;
        assert payload1_o = x"42"
            report "TC1 FAIL: payload1_o expected 0x42"
            severity error;
        assert crc_o = x"FF"
            report "TC1 FAIL: crc_o expected 0xFF"
            severity error;

        report "TC1: PASS";
        wait for C_CLK_PERIOD * 16;

        -- =====================================================================
        -- TC2: Two payload frame
        --   SOF=0xAA, LENGTH=0x02, CMD=0x20, P1=0x01, P2=0x02, CRC=0xAB
        -- =====================================================================
        report "TC2: Two payload frame";

        send_byte(x"AA", sda_i);   -- SOF
        send_byte(x"02", sda_i);   -- LENGTH = 2
        send_byte(x"20", sda_i);   -- CMD = DOUT_SET
        send_byte(x"01", sda_i);   -- PAYLOAD1
        send_byte(x"02", sda_i);   -- PAYLOAD2
        send_byte(x"AB", sda_i);   -- CRC

        wait for C_CLK_PERIOD * 8;

        assert cmd_o = x"20"
            report "TC2 FAIL: cmd_o expected 0x20"
            severity error;
        assert payload1_o = x"01"
            report "TC2 FAIL: payload1_o expected 0x01"
            severity error;
        assert payload2_o = x"02"
            report "TC2 FAIL: payload2_o expected 0x02"
            severity error;
        assert crc_o = x"AB"
            report "TC2 FAIL: crc_o expected 0xAB"
            severity error;

        report "TC2: PASS";
        wait for C_CLK_PERIOD * 16;

        -- =====================================================================
        -- TC3: Invalid LENGTH byte (not 0x01 or 0x02)
        --   Decoder should return to WAIT_SOF
        --   Then a valid frame after it should still be decoded correctly
        -- =====================================================================
        report "TC3: Invalid LENGTH";

        send_byte(x"AA", sda_i);   -- SOF
        send_byte(x"05", sda_i);   -- Invalid LENGTH -> back to WAIT_SOF

        -- Now send a valid frame immediately after
        send_byte(x"AA", sda_i);   -- SOF again
        send_byte(x"01", sda_i);   -- LENGTH = 1
        send_byte(x"30", sda_i);   -- CMD = DIN_READ
        send_byte(x"00", sda_i);   -- PAYLOAD1
        send_byte(x"CC", sda_i);   -- CRC

        wait for C_CLK_PERIOD * 8;

        assert cmd_o = x"30"
            report "TC3 FAIL: cmd_o expected 0x30 after recovery from invalid LENGTH"
            severity error;

        report "TC3: PASS";
        wait for C_CLK_PERIOD * 16;

        -- =====================================================================
        -- TC4: Reset mid-frame
        --   Start sending a frame, assert reset, release, send valid frame
        --   Decoder should restart cleanly
        -- =====================================================================
        report "TC4: Reset mid-frame";

        send_byte(x"AA", sda_i);   -- SOF
        send_byte(x"01", sda_i);   -- LENGTH

        -- Assert reset mid-frame
        rst_n_i <= '0';
        wait for C_CLK_PERIOD * 5;
        rst_n_i <= '1';
        wait for C_CLK_PERIOD * 8;

        -- Send valid frame after reset
        send_byte(x"AA", sda_i);
        send_byte(x"01", sda_i);
        send_byte(x"52", sda_i);   -- CMD = RESET
        send_byte(x"00", sda_i);
        send_byte(x"DD", sda_i);

        wait for C_CLK_PERIOD * 8;

        assert cmd_o = x"52"
            report "TC4 FAIL: cmd_o expected 0x52 after reset recovery"
            severity error;

        report "TC4: PASS";

        report "All test cases complete";
        wait;

    end process stim_p;

end architecture testbench;_o,
            busy_o      => busy_o,
            error_o     => error_o
        );

    -- -------------------------------------------------------------------------
    -- Clock generation
    -- -------------------------------------------------------------------------
    clk_i <= not clk_i after C_CLK_PERIOD / 2;

    -- -------------------------------------------------------------------------
    -- Stimulus process
    -- -------------------------------------------------------------------------
    stim_p : process
        variable ack_seen    : boolean;
        variable v_half_byte : std_logic_vector(7 downto 0) := x"AA";
    begin

        -- =====================================================================
        -- TC1: Normal transaction — address 0x42 write, two data bytes
        --      Expect: busy rises on START, two rx_valid pulses with
        --              rx_data = 0xAA then 0x55, busy falls after STOP.
        -- =====================================================================
        report "TC1: Normal transaction start";

        rst_n_i <= '0';
        wait for C_CLK_PERIOD * 5;
        rst_n_i <= '1';
        wait for C_CLK_PERIOD * 2;

        -- START
        i2c_start(scl_i, sda_i);
        wait for C_CLK_PERIOD;
        assert busy_o = '1'
            report "TC1 FAIL: busy_o should be high after START"
            severity error;

        -- Address 0x42 = "1000010", R/W = 0 → byte = 0x84
        i2c_send_byte(scl_i, sda_i, sda_drive_o, x"84", ack_seen);
        assert ack_seen
            report "TC1 FAIL: no ACK after address byte"
            severity error;

        -- Data byte 1: 0xAA
        i2c_send_byte(scl_i, sda_i, sda_drive_o, x"AA", ack_seen);
        wait for C_CLK_PERIOD * 2;
        assert rx_valid_o = '1'
            report "TC1 FAIL: rx_valid_o not pulsed after first data byte"
            severity error;
        assert rx_data_o = x"AA"
            report "TC1 FAIL: rx_data_o mismatch after first byte (expected 0xAA)"
            severity error;
        assert ack_seen
            report "TC1 FAIL: no ACK after first data byte"
            severity error;

        -- Data byte 2: 0x55
        i2c_send_byte(scl_i, sda_i, sda_drive_o, x"55", ack_seen);
        wait for C_CLK_PERIOD * 2;
        assert rx_valid_o = '1'
            report "TC1 FAIL: rx_valid_o not pulsed after second data byte"
            severity error;
        assert rx_data_o = x"55"
            report "TC1 FAIL: rx_data_o mismatch after second byte (expected 0x55)"
            severity error;

        -- STOP
        i2c_stop(scl_i, sda_i);
        wait for C_CLK_PERIOD * 3;
        assert busy_o = '0'
            report "TC1 FAIL: busy_o should be low after STOP"
            severity error;

        report "TC1: PASS";
        wait for C_SCL_HALF * 4;

        -- =====================================================================
        -- TC2: Address mismatch — send wrong address 0x55
        --      Expect: error_o pulses, no rx_valid, no sda_drive (no ACK),
        --              busy falls after STOP.
        -- =====================================================================
        report "TC2: Address mismatch start";

        i2c_start(scl_i, sda_i);

        -- Wrong address: 0x55 write = 0xAA
        i2c_send_byte(scl_i, sda_i, sda_drive_o, x"AA", ack_seen);
        wait for C_CLK_PERIOD * 2;
        assert error_o = '1'
            report "TC2 FAIL: error_o should pulse on address mismatch"
            severity error;
        assert ack_seen = false
            report "TC2 FAIL: slave should not ACK a mismatched address"
            severity error;
        assert rx_valid_o = '0'
            report "TC2 FAIL: rx_valid_o should not pulse on address mismatch"
            severity error;

        -- Send a data byte anyway — should be silently ignored
        i2c_send_byte(scl_i, sda_i, sda_drive_o, x"DE", ack_seen);
        wait for C_CLK_PERIOD * 2;
        assert rx_valid_o = '0'
            report "TC2 FAIL: rx_valid_o should not pulse in IGNORE state"
            severity error;

        i2c_stop(scl_i, sda_i);
        wait for C_CLK_PERIOD * 3;
        assert busy_o = '0'
            report "TC2 FAIL: busy_o should be low after STOP"
            severity error;

        report "TC2: PASS";
        wait for C_SCL_HALF * 4;

        -- =====================================================================
        -- TC3: Reset mid-transaction
        --      Expect: DUT returns to IDLE, busy falls, no rx_valid.
        -- =====================================================================
        report "TC3: Reset mid-transaction start";

        i2c_start(scl_i, sda_i);

        -- Correct address
        i2c_send_byte(scl_i, sda_i, sda_drive_o, x"84", ack_seen);

        -- Start sending a data byte but assert reset halfway through
        for i in 7 downto 4 loop
            i2c_send_bit(scl_i, sda_i, v_half_byte(i));
        end loop;

        -- Assert reset
        rst_n_i <= '0';
        wait for C_CLK_PERIOD * 3;
        assert busy_o = '0'
            report "TC3 FAIL: busy_o should be low after reset"
            severity error;
        assert rx_valid_o = '0'
            report "TC3 FAIL: rx_valid_o should not pulse during reset"
            severity error;

        rst_n_i <= '1';
        -- Release bus to idle
        scl_i <= '1';
        sda_i <= '1';
        wait for C_SCL_HALF * 4;

        report "TC3: PASS";

        -- =====================================================================
        -- TC4: Repeated START mid-transaction
        --      Send correct address + one byte, then issue repeated START
        --      and send a new correct address + new data byte.
        --      Expect: first byte received, then after repeated START
        --              the address phase restarts and second byte received.
        -- =====================================================================
        report "TC4: Repeated START start";

        i2c_start(scl_i, sda_i);

        -- Correct address
        i2c_send_byte(scl_i, sda_i, sda_drive_o, x"84", ack_seen);

        -- First data byte: 0x11
        i2c_send_byte(scl_i, sda_i, sda_drive_o, x"11", ack_seen);
        wait for C_CLK_PERIOD * 2;
        assert rx_data_o = x"11"
            report "TC4 FAIL: rx_data_o mismatch before repeated START (expected 0x11)"
            severity error;

        -- Repeated START (no STOP first)
        i2c_start(scl_i, sda_i);
        wait for C_CLK_PERIOD;
        assert busy_o = '1'
            report "TC4 FAIL: busy_o should remain high after repeated START"
            severity error;

        -- New correct address
        i2c_send_byte(scl_i, sda_i, sda_drive_o, x"84", ack_seen);
        assert ack_seen
            report "TC4 FAIL: no ACK after address following repeated START"
            severity error;

        -- Second data byte: 0x22
        i2c_send_byte(scl_i, sda_i, sda_drive_o, x"22", ack_seen);
        wait for C_CLK_PERIOD * 2;
        assert rx_valid_o = '1'
            report "TC4 FAIL: rx_valid_o not pulsed after byte following repeated START"
            severity error;
        assert rx_data_o = x"22"
            report "TC4 FAIL: rx_data_o mismatch after repeated START (expected 0x22)"
            severity error;

        i2c_stop(scl_i, sda_i);
        wait for C_CLK_PERIOD * 3;
        assert busy_o = '0'
            report "TC4 FAIL: busy_o should be low after final STOP"
            severity error;

        report "TC4: PASS";

        -- =====================================================================
        -- Done
        -- =====================================================================
        report "All test cases complete";
        wait;

    end process stim_p;

end architecture sim;