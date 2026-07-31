library ieee;
use ieee.std_logic_1164.all;

entity tb_tc_bldc_driver is
end entity;

architecture testbench of tb_tc_bldc_driver is
    signal clk_i   : std_logic := '0';
    signal rst_n_i : std_logic := '0';
    signal speed_i : std_logic_vector(7 downto 0) := (others => '0');
    signal pwm_a_o : std_logic;
    signal pwm_b_o : std_logic;
    signal pwm_c_o : std_logic;
begin
    clk_i <= not clk_i after 5 ns;

    dut : entity work.tc_bldc_driver
        generic map (
            PWM_PERIOD => 32
        )
        port map (
            clk_i   => clk_i,
            rst_n_i => rst_n_i,
            speed_i => speed_i,
            pwm_a_o => pwm_a_o,
            pwm_b_o => pwm_b_o,
            pwm_c_o => pwm_c_o
        );

    process
        variable a_high : boolean := false;
        variable a_low  : boolean := false;
        variable b_high : boolean := false;
        variable b_low  : boolean := false;
        variable c_high : boolean := false;
        variable c_low  : boolean := false;
    begin
        wait for 20 ns;

        assert pwm_a_o = '0' severity failure;
        assert pwm_b_o = '0' severity failure;
        assert pwm_c_o = '0' severity failure;

        rst_n_i <= '1';
        speed_i <= x"10";

        for i in 0 to 63 loop
            wait until rising_edge(clk_i);
            wait for 1 ns;
            a_high := a_high or pwm_a_o = '1';
            a_low  := a_low or pwm_a_o = '0';
            b_high := b_high or pwm_b_o = '1';
            b_low  := b_low or pwm_b_o = '0';
            c_high := c_high or pwm_c_o = '1';
            c_low  := c_low or pwm_c_o = '0';
        end loop;

        assert a_high and a_low severity failure;
        assert b_high and b_low severity failure;
        assert c_high and c_low severity failure;

        a_high := false;
        a_low  := false;
        b_high := false;
        b_low  := false;
        c_high := false;
        c_low  := false;
        speed_i <= x"90";

        for i in 0 to 63 loop
            wait until rising_edge(clk_i);
            wait for 1 ns;
            a_high := a_high or pwm_a_o = '1';
            a_low  := a_low or pwm_a_o = '0';
            b_high := b_high or pwm_b_o = '1';
            b_low  := b_low or pwm_b_o = '0';
            c_high := c_high or pwm_c_o = '1';
            c_low  := c_low or pwm_c_o = '0';
        end loop;

        assert a_high and a_low severity failure;
        assert b_high and b_low severity failure;
        assert c_high and c_low severity failure;

        speed_i <= x"00";
        wait for 1 ns;

        assert pwm_a_o = '0' severity failure;
        assert pwm_b_o = '0' severity failure;
        assert pwm_c_o = '0' severity failure;

        report "All tests passed";
        std.env.stop;
        wait;
    end process;
end architecture;
