library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tb_ADC_8_bit is
end entity;

architecture testbench of tb_ADC_8_bit is

  signal analog_in : real range -15.0 to +15.0 := 0.0;
  signal digital_out : std_logic_vector(7 downto 0);

  begin 

    uut: entity work.ADC_8_bit
        port map (
        analog_in => analog_in,
        digital_out => digital_out);

    process
    begin 

        -- Test case 1: 0.0 V
        analog_in <= 0.0;
        wait for 50 ns;
    
        assert (digital_out = x"00") 
        report "Test case 1 failed: Expected 0x00 for 0.0 V" severity error;

        -- Test case 2: +5.0 V
        analog_in <= 5.0;
        wait for 50 ns;
    
        assert (digital_out = x"40") 
        report "Test case 2 failed: Expected 0x40 for +5.0 V" severity error;

        -- Test case 3: -5.0 V
        analog_in <= -5.0;
        wait for 50 ns;
    
        assert (digital_out = x"C0") 
        report "Test case 3 failed: Expected 0xC0 for -5.0 V" severity error;

        -- Test case 4: +10.0 V
        analog_in <= 10.0;
        wait for 50 ns;
    
        assert (digital_out = x"7F") 
        report "Test case 4 failed: Expected 0x7F for +10.0 V" severity error;

        -- Test case 5: -10.0 V
        analog_in <= -10.0;
        wait for 50 ns;
    
        assert (digital_out = x"80") 
        report "Test case 5 failed: Expected 0x80 for -10.0 V" severity error;

        -- Test case 6: +15.0 V (saturation)
        analog_in <= 15.0;
        wait for 50 ns;
    
        assert (digital_out = x"7F") 
        report "Test case 6 failed: Expected 0x7F for +15.0 V" severity error;

        -- Test case 7: -15.0 V (saturation)
        analog_in <= -15.0;
        wait for 50 ns;
    
        assert (digital_out = x"80") 
        report "Test case 7 failed: Expected 0x80 for -15.0 V" severity error;
    
        report "ALL TESTS PASSED"
        severity note;
        wait;
        
        end process;

end testbench;

 