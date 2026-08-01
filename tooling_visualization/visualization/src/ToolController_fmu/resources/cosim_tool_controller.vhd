library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

-- ============================================================================
-- Co-simulation driver: Tool Controller
--
-- Wraps tool_controller_top UNTOUCHED. This side has no internal protocol
-- to synthesize (unlike the Base Unit's UART) - it's a direct pin-level
-- STEP driver.
--
-- Protocol (one line per call, stdin/stdout):
--   STEP <n_cycles> <scl_bus_in:0/1> <sda_bus_in:0/1> <dig_in:0-255> <adc0> <adc1> <adc2> <adc3>
--   -> RESULT <sda_drive_o> <dig_out> <pwm1_a> <pwm1_b> <pwm1_c> <pwm2_a> <pwm2_b> <pwm2_c>
--   QUIT
--
-- adc0..adc3 are reals in [-15.0, 15.0], matching analog_in_i's range.
--
-- IMPORTANT: see cosim_base_unit.vhd's step-size note - during I2C
-- activity this must be called with n_cycles=1, exchanging sda_bus_in
-- with the Base Unit driver's sda_drive_o every single call.
-- ============================================================================

entity cosim_tool_controller is
end entity cosim_tool_controller;

architecture cosim of cosim_tool_controller is

    constant CLOCK_FREQ_HZ : integer := 50_000_000;
    constant CLK_PERIOD    : time    := 1 sec / CLOCK_FREQ_HZ;

    signal clk_i   : std_logic := '0';
    signal rst_i   : std_logic := '1';

    signal i2c_scl_i       : std_logic := '1';
    signal i2c_sda_i       : std_logic := '1';
    signal i2c_sda_drive_o : std_logic;

    signal dig_in_i    : std_logic_vector(7 downto 0) := (others => '0');
    signal dig_out_o   : std_logic_vector(7 downto 0);
    signal analog_in_i : real_vector(3 downto 0) := (others => 0.0);

    signal pwm1_a_o, pwm1_b_o, pwm1_c_o : std_logic;
    signal pwm2_a_o, pwm2_b_o, pwm2_c_o : std_logic;

    function to_sl(v : integer) return std_logic is
    begin
        if v = 0 then
            return '0';
        else
            return '1';
        end if;
    end function;

    function to_int(v : std_logic) return integer is
    begin
        if v = '1' then
            return 1;
        else
            return 0;
        end if;
    end function;

begin

    ----------------------------------------------------------------------
    -- DUT: Tool Controller, untouched
    ----------------------------------------------------------------------
    dut : entity work.tool_controller_top
        generic map (
            I2C_ADDRESS => "1000010"  -- 0x42, must match cosim_base_unit's TC_I2C_ADDRESS
        )
        port map (
            clk_i           => clk_i,
            rst_n_i         => not rst_i,
            i2c_scl_i       => i2c_scl_i,
            i2c_sda_i       => i2c_sda_i,
            i2c_sda_drive_o => i2c_sda_drive_o,
            dig_in_i        => dig_in_i,
            dig_out_o       => dig_out_o,
            analog_in_i     => analog_in_i,
            pwm1_a_o        => pwm1_a_o,
            pwm1_b_o        => pwm1_b_o,
            pwm1_c_o        => pwm1_c_o,
            pwm2_a_o        => pwm2_a_o,
            pwm2_b_o        => pwm2_b_o,
            pwm2_c_o        => pwm2_c_o
        );

    ----------------------------------------------------------------------
    -- STEP protocol driver
    ----------------------------------------------------------------------
    driver_p : process
        variable line_in, line_out : line;
        variable cmd_v      : string(1 to 4);
        variable n_cycles_v : integer;
        variable scl_in_v   : integer;
        variable sda_in_v   : integer;
        variable dig_in_v   : integer;
        variable adc0_v, adc1_v, adc2_v, adc3_v : real;
    begin
        rst_i <= '1';
        wait for CLK_PERIOD * 5;
        rst_i <= '0';

        loop
            readline(input, line_in);
            read(line_in, cmd_v);

            if cmd_v = "STEP" then
                read(line_in, n_cycles_v);
                read(line_in, scl_in_v);
                read(line_in, sda_in_v);
                read(line_in, dig_in_v);
                read(line_in, adc0_v);
                read(line_in, adc1_v);
                read(line_in, adc2_v);
                read(line_in, adc3_v);

                i2c_scl_i   <= to_sl(scl_in_v);
                i2c_sda_i   <= to_sl(sda_in_v);
                dig_in_i    <= std_logic_vector(to_unsigned(dig_in_v, 8));
                analog_in_i <= (adc0_v, adc1_v, adc2_v, adc3_v);

                for i in 1 to n_cycles_v loop
                    clk_i <= '0';
                    wait for CLK_PERIOD / 2;
                    clk_i <= '1';
                    wait for CLK_PERIOD / 2;
                end loop;

                write(line_out, string'("RESULT "));
                write(line_out, to_int(i2c_sda_drive_o));
                write(line_out, string'(" "));
                write(line_out, to_integer(unsigned(dig_out_o)));
                write(line_out, string'(" "));
                write(line_out, to_int(pwm1_a_o));
                write(line_out, string'(" "));
                write(line_out, to_int(pwm1_b_o));
                write(line_out, string'(" "));
                write(line_out, to_int(pwm1_c_o));
                write(line_out, string'(" "));
                write(line_out, to_int(pwm2_a_o));
                write(line_out, string'(" "));
                write(line_out, to_int(pwm2_b_o));
                write(line_out, string'(" "));
                write(line_out, to_int(pwm2_c_o));
                writeline(output, line_out);

            elsif cmd_v = "QUIT" then
                exit;
            end if;
        end loop;
        wait;
    end process driver_p;

end architecture cosim;