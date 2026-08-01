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

    signal eeprom_mem : memory_t := (
        0 => x"0101",
        1 => x"1000",
        3 => x"1005",   -- MOTOR_SET_SPEED, motor 0, speed 5
        4 => x"2001",   -- DOUT_SET, bitmask 0x01
        5 => x"1103",   -- wait — check nibble packing against bu_frame_encoder's mapping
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