library ieee;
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

end architecture testbench;