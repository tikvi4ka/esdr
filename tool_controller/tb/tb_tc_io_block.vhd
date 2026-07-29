library ieee;
use ieee.std_logic_1164.all;

entity tb_tc_io_block is
end entity;

architecture testbench of tb_tc_io_block is
    signal clk_i          : std_logic := '0';
    signal rst_n_i        : std_logic := '0';
    signal estop_i        : std_logic := '0';
    signal reg_dig_out_i  : std_logic_vector(7 downto 0) := (others => '0');
    signal reg_dig_wr_i   : std_logic := '0';
    signal reg_m0_speed_i : std_logic_vector(7 downto 0) := (others => '0');
    signal reg_m0_wr_i    : std_logic := '0';
    signal reg_m1_speed_i : std_logic_vector(7 downto 0) := (others => '0');
    signal reg_m1_wr_i    : std_logic := '0';
    signal tool_busy_i    : std_logic := '0';
    signal fault_i        : std_logic := '0';
    signal dig_in_i       : std_logic_vector(7 downto 0) := (others => '0');
    signal dig_out_o      : std_logic_vector(7 downto 0);
    signal analog_in_i    : real_vector(3 downto 0) := (others => 0.0);
    signal pwm1_a_o       : std_logic;
    signal pwm1_b_o       : std_logic;
    signal pwm1_c_o       : std_logic;
    signal pwm2_a_o       : std_logic;
    signal pwm2_b_o       : std_logic;
    signal pwm2_c_o       : std_logic;
    signal dig_in_o       : std_logic_vector(7 downto 0);
    signal adc_data_o     : std_logic_vector(7 downto 0);
    signal adc_ch_i       : std_logic_vector(1 downto 0) := (others => '0');
    signal status_byte_o  : std_logic_vector(7 downto 0);
begin
    clk_i <= not clk_i after 5 ns;

    dut : entity work.tc_io_block
        port map (
            clk_i          => clk_i,
            rst_n_i        => rst_n_i,
            estop_i        => estop_i,
            reg_dig_out_i  => reg_dig_out_i,
            reg_dig_wr_i   => reg_dig_wr_i,
            reg_m0_speed_i => reg_m0_speed_i,
            reg_m0_wr_i    => reg_m0_wr_i,
            reg_m1_speed_i => reg_m1_speed_i,
            reg_m1_wr_i    => reg_m1_wr_i,
            tool_busy_i    => tool_busy_i,
            fault_i        => fault_i,
            dig_in_i       => dig_in_i,
            dig_out_o      => dig_out_o,
            analog_in_i    => analog_in_i,
            pwm1_a_o       => pwm1_a_o,
            pwm1_b_o       => pwm1_b_o,
            pwm1_c_o       => pwm1_c_o,
            pwm2_a_o       => pwm2_a_o,
            pwm2_b_o       => pwm2_b_o,
            pwm2_c_o       => pwm2_c_o,
            dig_in_o       => dig_in_o,
            adc_data_o     => adc_data_o,
            adc_ch_i       => adc_ch_i,
            status_byte_o  => status_byte_o
        );

    process
    begin
        wait for 20 ns;
        rst_n_i <= '1';
        wait until rising_edge(clk_i);

        dig_in_i <= x"A5";
        reg_dig_out_i <= x"05";
        reg_dig_wr_i <= '1';
        wait until rising_edge(clk_i);
        wait for 1 ns;

        assert dig_in_o = x"A5" severity failure;
        assert dig_out_o = x"05" severity failure;
        assert status_byte_o(4) = '1' severity failure;

        reg_dig_wr_i <= '0';
        reg_m0_speed_i <= x"20";
        reg_m0_wr_i <= '1';
        wait until rising_edge(clk_i);
        wait for 1 ns;

        assert status_byte_o(3) = '1' severity failure;

        reg_m0_wr_i <= '0';
        analog_in_i(1) <= 5.0;
        adc_ch_i <= "01";
        wait for 30 ns;

        assert adc_data_o = x"40" severity failure;

        tool_busy_i <= '1';
        fault_i <= '1';
        wait for 1 ns;

        assert status_byte_o(2) = '1' severity failure;
        assert status_byte_o(6) = '1' severity failure;

        estop_i <= '1';
        wait for 1 ns;

        assert dig_out_o = x"00" severity failure;
        assert status_byte_o(3) = '0' severity failure;
        assert status_byte_o(7) = '1' severity failure;

        report "All tests passed";
        std.env.stop;
        wait;
    end process;
end architecture;
