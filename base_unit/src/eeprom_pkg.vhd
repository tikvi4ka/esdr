library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

package eeprom_pkg is

    constant EEPROM_ADDR_WIDTH : integer := 8;
    constant EEPROM_DATA_WIDTH : integer := 16;

    subtype eeprom_addr_t is std_logic_vector(EEPROM_ADDR_WIDTH-1 downto 0);
    subtype eeprom_data_t is std_logic_vector(EEPROM_DATA_WIDTH-1 downto 0);

    constant MAX_INSTRUCTIONS : integer := 100;

end package;

package body eeprom_pkg is
end package body;