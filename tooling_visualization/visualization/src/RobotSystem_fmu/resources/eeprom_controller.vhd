library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity eeprom_controller is
    port(
        clk          : in  std_logic;
        rst          : in  std_logic;

        start_read   : in  std_logic;
        address      : in  std_logic_vector(7 downto 0);

        data_out     : out std_logic_vector(15 downto 0);
        data_valid   : out std_logic
    );
end entity;

architecture rtl of eeprom_controller is

    type memory_t is array (0 to 255) of std_logic_vector(15 downto 0);

    -- Sequence at seq_id = 3 (Scenario A - normal operation, matches
    -- tb_integration_bu_tc.vhd's START command):
    --   addr 3: MOTOR_SET_SPEED  motor_id=0, speed=5   -> 0x1005
    --   addr 4: DOUT_SET         bitmask=0x01           -> 0x2001
    --   addr 5: MOTOR_STOP       motor_id=0             -> 0x1103
    --   addr 6: 0x0000 (default fill) = terminator, ends the sequence
    --
    -- seq_id = 10: intentionally unprogrammed - Scenario B (fault path,
    -- Invalid Sequence ID)
    --
    -- Sequence at seq_id = 20 (Scenario C - full IO coverage demo):
    --   addr 20: MOTOR_SET_SPEED  motor 0, speed 8       -> 0x1008
    --   addr 21: MOTOR_SET_SPEED  motor 1, speed 5       -> 0x1015
    --   addr 22: DOUT_SET         bitmask=0xCC           -> 0x20CC
    --   addr 23: DIN_READ                                -> 0x3000
    --   addr 24: ADC_READ         channel 0               -> 0x4000
    --   addr 25: ADC_READ         channel 1               -> 0x4010
    --   addr 26: ADC_READ         channel 2               -> 0x4020
    --   addr 27: ADC_READ         channel 3               -> 0x4030
    --   addr 28: 0x0000 (default fill) = terminator, ends the sequence
    --
    -- NOTE: seq_id=20 intentionally has NO MOTOR_STOP_ALL before its
    -- terminator, so motor0/motor1 stay spun up (speeds 8 and 5) for the
    -- rest of the run once the sequence starts - makes it easy to glance
    -- at the twin visualization any time afterward without racing a
    -- wind-down back to 0.
    --
    -- Sequence at seq_id = 30 (Scenario D, stage 1 - "roughing pass" on
    -- the main spindle, part of the twin-spindle machining-cycle demo).
    -- cosim_robot_system.vhd's driver_p automatically chains straight
    -- into seq_id=40 once this stage reaches sys_state=Done - no second
    -- external trigger needed.
    --   addr 30: MOTOR_SET_SPEED  motor 0, speed 10       -> 0x100A
    --   addr 31: DOUT_SET         bitmask=0x03 (clamp+coolant) -> 0x2003
    --   addr 32: DIN_READ         (tool-at-limit checkpoint) -> 0x3000
    --   addr 33: ADC_READ         channel 0 (diameter feedback) -> 0x4000
    --   addr 34: MOTOR_STOP_ALL                            -> 0x1200
    --   addr 35: 0x0000 (default fill) = terminator, ends the sequence
    --
    -- Sequence at seq_id = 40 (Scenario D, stage 2 - "parting-off" pass
    -- on the sub-spindle, auto-chained after seq_id=30 completes):
    --   addr 40: MOTOR_SET_SPEED  motor 1, speed 6         -> 0x1016
    --   addr 41: DOUT_SET         bitmask=0x0C (roughing-done+finishing) -> 0x200C
    --   addr 42: ADC_READ         channel 1 (vibration feedback) -> 0x4010
    --   addr 43: MOTOR_STOP_ALL                            -> 0x1200
    --   addr 44: DOUT_SET         bitmask=0x30 (clamp-open+part-complete) -> 0x2030
    --   addr 45: 0x0000 (default fill) = terminator, ends the sequence
    --
    -- Addresses 35-39 are left as the default 0x0000 gap on purpose: the
    -- BU's fetch FSM treats the first 0x0000 word as "sequence done," so
    -- stage 1 and stage 2 cannot be contiguous or stage 1 would run
    -- straight into stage 2's own instructions instead of terminating.
    signal eeprom_mem : memory_t := (
        3  => x"1005",
        4  => x"2001",
        5  => x"1103",

        20 => x"1008",
        21 => x"1015",
        22 => x"20CC",
        23 => x"3000",
        24 => x"4000",
        25 => x"4010",
        26 => x"4020",
        27 => x"4030",

        30 => x"100A",
        31 => x"2003",
        32 => x"3000",
        33 => x"4000",
        34 => x"1200",

        40 => x"1016",
        41 => x"200C",
        42 => x"4010",
        43 => x"1200",
        44 => x"2030",

        others => x"0000"
    );

begin

    process(clk)
    begin
        if rising_edge(clk) then

            if rst = '1' then
                data_out   <= (others => '0');
                data_valid <= '0';

            elsif start_read = '1' then
                data_out <= eeprom_mem(to_integer(unsigned(address)));
                data_valid <= '1';

            else
                data_valid <= '0';
            end if;

        end if;
    end process;

end architecture;