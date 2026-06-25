library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity sequence_fetch is
    port(
        clk             : in std_logic;
        rst             : in std_logic;
        sequence_start  : in std_logic;

        instruction     : out std_logic_vector(15 downto 0);
        instruction_addr: out std_logic_vector(7 downto 0)
    );
end entity;

architecture rtl of sequence_fetch is

    signal pc : unsigned(7 downto 0);

begin

    process(clk)
    begin
        if rising_edge(clk) then

            if rst = '1' then
                pc <= (others => '0');

            elsif sequence_start = '1' then
                pc <= pc + 1;
            end if;

        end if;
    end process;

    instruction_addr <= std_logic_vector(pc);
    instruction <= (others => '0');

end architecture;