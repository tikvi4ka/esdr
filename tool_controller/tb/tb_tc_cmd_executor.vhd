library ieee;
use ieee.std_logic_1164.all;

entity tb_tc_cmd_executor is
end entity;

architecture testbench of tb_tc_cmd_executor is
    signal clk_i                     : std_logic := '0';
    signal rst_n_i                   : std_logic := '0';
    signal cmd_valid_i               : std_logic := '0';
    signal cmd_motor_set_speed_i     : std_logic := '0';
    signal cmd_motor_stop_i          : std_logic := '0';
    signal cmd_motor_stop_all_i      : std_logic := '0';
    signal cmd_dout_set_i            : std_logic := '0';
    signal cmd_dout_set_pin_i        : std_logic := '0';
    signal cmd_din_read_i            : std_logic := '0';
    signal cmd_adc_read_i            : std_logic := '0';
    signal cmd_status_get_i          : std_logic := '0';
    signal cmd_estop_i               : std_logic := '0';
    signal cmd_reset_i               : std_logic := '0';
    signal payload1_i                : std_logic_vector(7 downto 0) := (others => '0');
    signal payload2_i                : std_logic_vector(7 downto 0) := (others => '0');
    signal reg_dig_out_o             : std_logic_vector(7 downto 0);
    signal reg_dig_wr_o              : std_logic;
    signal reg_m0_speed_o            : std_logic_vector(7 downto 0);
    signal reg_m0_wr_o               : std_logic;
    signal reg_m1_speed_o            : std_logic_vector(7 downto 0);
    signal reg_m1_wr_o               : std_logic;
    signal adc_channel_o             : std_logic_vector(1 downto 0);
    signal ack_required_o            : std_logic;
    signal nack_required_o           : std_logic;
    signal data_required_o           : std_logic;
    signal error_code_o              : std_logic_vector(7 downto 0);
    signal estop_o                   : std_logic;
    signal tool_busy_o               : std_logic;
    signal estop_active_o            : std_logic;
    signal fault_o                   : std_logic;
begin
    clk_i <= not clk_i after 5 ns;

    dut : entity work.tc_cmd_executor
        port map (
            clk_i                     => clk_i,
            rst_n_i                   => rst_n_i,
            cmd_valid_i               => cmd_valid_i,
            cmd_motor_set_speed_i     => cmd_motor_set_speed_i,
            cmd_motor_stop_i          => cmd_motor_stop_i,
            cmd_motor_stop_all_i      => cmd_motor_stop_all_i,
            cmd_dout_set_i            => cmd_dout_set_i,
            cmd_dout_set_pin_i        => cmd_dout_set_pin_i,
            cmd_din_read_i            => cmd_din_read_i,
            cmd_adc_read_i            => cmd_adc_read_i,
            cmd_status_get_i          => cmd_status_get_i,
            cmd_estop_i               => cmd_estop_i,
            cmd_reset_i               => cmd_reset_i,
            payload1_i                => payload1_i,
            payload2_i                => payload2_i,
            reg_dig_out_o             => reg_dig_out_o,
            reg_dig_wr_o              => reg_dig_wr_o,
            reg_m0_speed_o            => reg_m0_speed_o,
            reg_m0_wr_o               => reg_m0_wr_o,
            reg_m1_speed_o            => reg_m1_speed_o,
            reg_m1_wr_o               => reg_m1_wr_o,
            adc_channel_o             => adc_channel_o,
            ack_required_o            => ack_required_o,
            nack_required_o           => nack_required_o,
            data_required_o           => data_required_o,
            error_code_o              => error_code_o,
            estop_o                   => estop_o,
            tool_busy_o               => tool_busy_o,
            estop_active_o            => estop_active_o,
            fault_o                   => fault_o
        );

    process
    begin
        wait for 20 ns;
        rst_n_i <= '1';
        wait until rising_edge(clk_i);

        payload1_i <= x"00";
        payload2_i <= x"64";
        cmd_motor_set_speed_i <= '1';
        cmd_valid_i <= '1';
        wait until rising_edge(clk_i);
        wait for 1 ns;

        assert reg_m0_speed_o = x"64" severity failure;
        assert reg_m0_wr_o = '1' severity failure;
        assert ack_required_o = '1' severity failure;
        assert nack_required_o = '0' severity failure;

        cmd_valid_i <= '0';
        cmd_motor_set_speed_i <= '0';
        wait until rising_edge(clk_i);

        payload1_i <= x"02";
        cmd_motor_set_speed_i <= '1';
        cmd_valid_i <= '1';
        wait until rising_edge(clk_i);
        wait for 1 ns;

        assert nack_required_o = '1' severity failure;
        assert error_code_o = x"01" severity failure;
        assert fault_o = '1' severity failure;

        cmd_valid_i <= '0';
        cmd_motor_set_speed_i <= '0';
        wait until rising_edge(clk_i);

        cmd_estop_i <= '1';
        cmd_valid_i <= '1';
        wait until rising_edge(clk_i);
        wait for 1 ns;

        assert estop_active_o = '1' severity failure;
        assert reg_m0_speed_o = x"00" severity failure;
        assert reg_m1_speed_o = x"00" severity failure;
        assert reg_dig_out_o = x"00" severity failure;
        assert ack_required_o = '1' severity failure;

        cmd_estop_i <= '0';
        cmd_dout_set_i <= '1';
        payload1_i <= x"FF";
        wait until rising_edge(clk_i);
        wait for 1 ns;

        assert nack_required_o = '1' severity failure;
        assert error_code_o = x"07" severity failure;
        assert reg_dig_out_o = x"00" severity failure;

        cmd_dout_set_i <= '0';
        cmd_reset_i <= '1';
        wait until rising_edge(clk_i);
        wait for 1 ns;

        assert estop_active_o = '0' severity failure;
        assert fault_o = '0' severity failure;
        assert ack_required_o = '1' severity failure;

        report "All tests passed";
        std.env.stop;
        wait;
    end process;
end architecture;
