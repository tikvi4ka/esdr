library ieee;
use ieee.std_logic_1164.all;

entity tb_eeprom_controller is
end entity;

architecture sim of tb_eeprom_controller is

    signal clk        : std_logic := '0';
    signal rst        : std_logic := '1';
    signal start_read : std_logic := '0';
    signal address    : std_logic_vector(7 downto 0) := (others => '0');
    signal data_out   : std_logic_vector(15 downto 0);
    signal valid      : std_logic;

begin

    clk <= not clk after 5 ns;

    uut : entity work.eeprom_controller
        port map (
            clk => clk,
            rst => rst,
            start_read => start_read,
            address => address,
            data_out => data_out,
            data_valid => valid
        );

    process
    begin
        wait for 20 ns;
        rst <= '0';

        address <= x"00";
        start_read <= '1';

        wait for 10 ns;
        start_read <= '0';

        wait;
    end process;

end architecture;