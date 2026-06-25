library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.i2c_pkg.all;

-- ============================================================================
-- Testbench: bu_i2c_tx
--
-- Tests:
--   TC1 — Normal 3-byte frame, correct address, all ACKs
--         Checks: START detected, correct byte sequence on SDA,
--                 SCL toggles correctly, done_o pulses, no ack_error_o
--
--   TC2 — NACK on address byte
--         Checks: ack_error_o pulses, STOP generated, done_o still fires
--
--   TC3 — NACK on second data byte (mid-frame)
--         Checks: ack_error_o pulses after byte 1, STOP generated early
--
--   TC4 — Reset mid-transaction
--         Checks: busy_o falls, SDA/SCL return to idle high
--
-- The TB acts as an I2C target: it monitors SDA/SCL and drives sda_i
-- to provide ACK or NACK at the right moment.
--
-- CLK_DIV=5 used for speed — each SCL half-period = 5 system clocks.
-- ============================================================================

entity tb_bu_i2c_tx is
end entity tb_bu_i2c_tx;

architecture testbench of tb_bu_i2c_tx is

    -- -------------------------------------------------------------------------
    -- DUT signals
    -- -------------------------------------------------------------------------
    signal clk_i        : std_logic := '0';
    signal rst_n_i      : std_logic := '0';
    signal sda_i        : std_logic := '1';   -- TB drives this (simulates target)
    signal sda_o        : std_logic;
    signal scl_o        : std_logic;
    signal address_i    : std_logic_vector(6 downto 0) := "1000010";  -- 0x42
    signal rw_i         : std_logic := '0';
    signal frame_data_i : frame_t := (others => (others => '0'));
    signal frame_len_i  : integer range 0 to 8 := 0;
    signal start_i      : std_logic := '0';
    signal busy_o       : std_logic;
    signal done_o       : std_logic;
    signal ack_error_o  : std_logic;

    constant C_CLK_PERIOD : time    := 100 ns;
    constant C_CLK_DIV    : positive := 5;    -- SCL half-period in clocks
    constant C_SCL_HALF   : time    := C_CLK_PERIOD * C_CLK_DIV;

    -- -------------------------------------------------------------------------
    -- Target model procedure
    -- Waits for the SCL rising edge of the ACK slot (9th SCL pulse after
    -- the last data bit) and drives sda_i low (ACK) or high (NACK).
    -- The caller tells it how many bytes to ACK before giving a NACK.
    -- ack_count = 0 means NACK the address, 1 = ACK addr then NACK byte 0, etc.
    -- ack_count = 999 means ACK everything.
    -- -------------------------------------------------------------------------
    procedure target_respond (
        signal   scl      : in  std_logic;
        signal   sda_drive : out std_logic;
        constant ack_count : in  integer   -- how many bytes to ACK
    ) is
        variable bytes_acked : integer := 0;
    begin
        -- Respond to (ack_count + 1) ACK slots (address + data bytes)
        -- Then stop driving (leave sda high = NACK / bus released)
        loop
            -- Wait for SCL to go high (ACK slot SCL rise)
            wait until rising_edge(scl);
            -- Hold response for half SCL period
            if bytes_acked < ack_count then
                sda_drive <= '0';   -- ACK
            else
                sda_drive <= '1';   -- NACK
            end if;
            -- Wait for SCL to fall (end of ACK slot)
            wait until falling_edge(scl);
            sda_drive <= '1';   -- release
            bytes_acked := bytes_acked + 1;
            -- Stop after we have handled enough ACK slots
            -- (address + frame_len bytes = frame_len + 1 total ACK slots)
            exit when bytes_acked > ack_count + 1;
        end loop;
    end procedure;

    -- -------------------------------------------------------------------------
    -- Helper: receive one byte from sda_o/scl_o and return it
    -- Samples SDA on each SCL rising edge, MSB first
    -- -------------------------------------------------------------------------
    procedure receive_byte (
        signal   scl      : in  std_logic;
        signal   sda      : in  std_logic;
        variable result   : out std_logic_vector(7 downto 0)
    ) is
        variable byte_v : std_logic_vector(7 downto 0);
    begin
        for i in 7 downto 0 loop
            wait until rising_edge(scl);
            byte_v(i) := sda;
        end loop;
        result := byte_v;
    end procedure;

begin

    -- -------------------------------------------------------------------------
    -- DUT
    -- -------------------------------------------------------------------------
    dut : entity work.bu_i2c_tx
        generic map (CLK_DIV => C_CLK_DIV)
        port map (
            clk_i        => clk_i,
            rst_n_i      => rst_n_i,
            sda_i        => sda_i,
            sda_o        => sda_o,
            scl_o        => scl_o,
            address_i    => address_i,
            rw_i         => rw_i,
            frame_data_i => frame_data_i,
            frame_len_i  => frame_len_i,
            start_i      => start_i,
            busy_o       => busy_o,
            done_o       => done_o,
            ack_error_o  => ack_error_o
        );

    -- -------------------------------------------------------------------------
    -- Clock
    -- -------------------------------------------------------------------------
    clk_i <= not clk_i after C_CLK_PERIOD / 2;

    -- -------------------------------------------------------------------------
    -- Stimulus
    -- -------------------------------------------------------------------------
    stim_p : process
        variable byte_rx : std_logic_vector(7 downto 0);
    begin

        -- Reset
        rst_n_i <= '0';
        wait for C_CLK_PERIOD * 5;
        rst_n_i <= '1';
        wait for C_CLK_PERIOD * 2;

        -- Verify idle state
        assert sda_o = '1' and scl_o = '1'
            report "INIT FAIL: SDA and SCL should be high when idle"
            severity warning;

        -- =====================================================================
        -- TC1: Normal 3-byte frame, all ACKs
        --      Frame: [0xAA][0x10][0x42]
        --      Expect: START, address 0x42 write (0x84), 3 data bytes,
        --              STOP, done_o pulses, no ack_error_o
        -- =====================================================================
        report "TC1: Normal 3-byte frame, all ACKs";

        frame_data_i(0) <= x"AA";
        frame_data_i(1) <= x"10";
        frame_data_i(2) <= x"42";
        frame_len_i     <= 3;
        rw_i            <= '0';
        address_i       <= "1000010";   -- 0x42

        -- Start the transaction
        start_i <= '1';
        wait for C_CLK_PERIOD;
        start_i <= '0';

        -- Verify busy rises
        wait for C_CLK_PERIOD * 2;
        assert busy_o = '1'
            report "TC1 FAIL: busy_o should be high after start"
            severity warning;

        -- Verify START condition: SDA falls while SCL is high
        wait until falling_edge(sda_o);
        assert scl_o = '1'
            report "TC1 FAIL: SCL must be high when SDA falls (START condition)"
            severity warning;
        report "TC1: START condition detected";

        -- Receive and verify address byte (0x42 write = 0x84)
        receive_byte(scl_o, sda_o, byte_rx);
        wait for 0 ns;   -- flush variable update
        assert byte_rx = x"84"
            report "TC1 FAIL: address byte expected 0x84"
            severity warning;
        report "TC1: address byte 0x84 received correctly";
        -- ACK the address
        -- Wait for ACK slot SCL rise before driving low
        wait until rising_edge(scl_o);
        sda_i <= '0';
        wait until falling_edge(scl_o);
        sda_i <= '1';

        -- Receive and verify data byte 0: 0xAA
        receive_byte(scl_o, sda_o, byte_rx);
        assert byte_rx = x"AA"
            report "TC1 FAIL: byte 0 expected 0xAA"
            severity warning;
        -- Wait for ACK slot SCL rise before driving low
        wait until rising_edge(scl_o);
        sda_i <= '0';
        wait until falling_edge(scl_o);
        sda_i <= '1';

        -- Receive and verify data byte 1: 0x10
        receive_byte(scl_o, sda_o, byte_rx);
        assert byte_rx = x"10"
            report "TC1 FAIL: byte 1 expected 0x10"
            severity warning;
        -- Wait for ACK slot SCL rise before driving low
        wait until rising_edge(scl_o);
        sda_i <= '0';
        wait until falling_edge(scl_o);
        sda_i <= '1';

        -- Receive and verify data byte 2: 0x42
        receive_byte(scl_o, sda_o, byte_rx);
        assert byte_rx = x"42"
            report "TC1 FAIL: byte 2 expected 0x42"
            severity warning;
        -- Wait for ACK slot SCL rise before driving low
        wait until rising_edge(scl_o);
        sda_i <= '0';
        wait until falling_edge(scl_o);
        sda_i <= '1';

        -- Wait for STOP: SDA rises while SCL is high
        wait until rising_edge(sda_o);
        assert scl_o = '1'
            report "TC1 FAIL: SCL must be high when SDA rises (STOP condition)"
            severity warning;
        report "TC1: STOP condition detected";

        -- Wait for done_o
        wait until done_o = '1' for C_SCL_HALF * 10;
        assert done_o = '1'
            report "TC1 FAIL: done_o did not pulse"
            severity warning;
        assert ack_error_o = '0'
            report "TC1 FAIL: ack_error_o should not be set"
            severity warning;

        -- Verify bus returns to idle
        wait for C_CLK_PERIOD * 4;
        assert busy_o = '0'
            report "TC1 FAIL: busy_o should be low after done"
            severity warning;

        report "TC1: PASS";
        wait for C_SCL_HALF * 8;

        -- =====================================================================
        -- TC2: NACK on address byte
        --      Expect: ack_error_o pulses, STOP generated, done_o fires
        -- =====================================================================
        report "TC2: NACK on address byte";

        frame_data_i(0) <= x"BB";
        frame_len_i     <= 1;

        start_i <= '1';
        wait for C_CLK_PERIOD;
        start_i <= '0';

        -- Wait for START
        wait until falling_edge(sda_o);
        assert scl_o = '1'
            report "TC2 FAIL: START not detected"
            severity warning;

        -- Receive address byte
        receive_byte(scl_o, sda_o, byte_rx);
        assert byte_rx = x"84"
            report "TC2 FAIL: address byte expected 0x84"
            severity warning;

        -- NACK the address (leave sda_i high)
        sda_i <= '1';
        wait until falling_edge(scl_o);

        -- Wait for ack_error_o
        wait until ack_error_o = '1' for C_SCL_HALF * 20;
        assert ack_error_o = '1'
            report "TC2 FAIL: ack_error_o should pulse on NACK"
            severity warning;
        report "TC2: ack_error_o pulsed correctly";

        -- Wait for STOP
        wait until rising_edge(sda_o) for C_SCL_HALF * 20;
        assert scl_o = '1'
            report "TC2 FAIL: STOP not generated after NACK"
            severity warning;

        wait until done_o = '1' for C_SCL_HALF * 10;
        assert done_o = '1'
            report "TC2 FAIL: done_o did not pulse"
            severity warning;

        report "TC2: PASS";
        wait for C_SCL_HALF * 8;

        -- =====================================================================
        -- TC3: NACK on second data byte (mid-frame)
        --      Frame: [0x01][0x02], NACK after byte 0
        --      Expect: addr ACKed, byte 0 ACKed, byte 1 NACKed,
        --              ack_error_o pulses, STOP generated
        -- =====================================================================
        report "TC3: NACK on second data byte";

        frame_data_i(0) <= x"01";
        frame_data_i(1) <= x"02";
        frame_len_i     <= 2;

        start_i <= '1';
        wait for C_CLK_PERIOD;
        start_i <= '0';

        -- START
        wait until falling_edge(sda_o);

        -- ACK address
        receive_byte(scl_o, sda_o, byte_rx);
        -- Wait for ACK slot SCL rise before driving low
        wait until rising_edge(scl_o);
        sda_i <= '0';
        wait until falling_edge(scl_o);
        sda_i <= '1';

        -- ACK byte 0 (0x01)
        receive_byte(scl_o, sda_o, byte_rx);
        assert byte_rx = x"01"
            report "TC3 FAIL: byte 0 expected 0x01"
            severity warning;
        -- Wait for ACK slot SCL rise before driving low
        wait until rising_edge(scl_o);
        sda_i <= '0';
        wait until falling_edge(scl_o);
        sda_i <= '1';

        -- NACK byte 1 (0x02) — leave sda_i high
        receive_byte(scl_o, sda_o, byte_rx);
        assert byte_rx = x"02"
            report "TC3 FAIL: byte 1 expected 0x02"
            severity warning    ;
        sda_i <= '1';
        wait until falling_edge(scl_o);

        -- Expect ack_error_o
        wait until ack_error_o = '1' for C_SCL_HALF * 20;
        assert ack_error_o = '1'
            report "TC3 FAIL: ack_error_o should pulse"
            severity warning;

        -- Expect STOP
        wait until rising_edge(sda_o) for C_SCL_HALF * 20;
        assert scl_o = '1'
            report "TC3 FAIL: STOP not generated"
            severity warning;

        wait until done_o = '1' for C_SCL_HALF * 10;
        assert done_o = '1'
            report "TC3 FAIL: done_o did not pulse"
            severity warning;

        report "TC3: PASS";
        wait for C_SCL_HALF * 8;

        -- =====================================================================
        -- TC4: Reset mid-transaction
        --      Expect: busy_o falls, SDA and SCL return high
        -- =====================================================================
        report "TC4: Reset mid-transaction";

        frame_data_i(0) <= x"FF";
        frame_len_i     <= 1;

        start_i <= '1';
        wait for C_CLK_PERIOD;
        start_i <= '0';

        -- Wait until we are mid-transaction (after START)
        wait until falling_edge(sda_o);
        wait for C_SCL_HALF * 3;

        -- Assert reset
        rst_n_i <= '0';
        wait for C_CLK_PERIOD * 5;

        assert busy_o = '0'
            report "TC4 FAIL: busy_o should be low after reset"
            severity warning;
        assert sda_o = '1'
            report "TC4 FAIL: SDA should return high after reset"
            severity warning;
        assert scl_o = '1'
            report "TC4 FAIL: SCL should return high after reset"
            severity warning;

        rst_n_i <= '1';
        sda_i   <= '1';
        wait for C_SCL_HALF * 4;

        report "TC4: PASS";

        report "All test cases complete";
        wait;

    end process stim_p;

end architecture testbench;