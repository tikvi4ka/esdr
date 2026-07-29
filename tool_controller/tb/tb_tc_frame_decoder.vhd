library ieee;
use ieee.std_logic_1164.all;

entity tb_tc_frame_decoder is
end entity;

architecture testbench of tb_tc_frame_decoder is
    signal clk_i                  : std_logic := '0';
    signal rst_i                  : std_logic := '1';
    signal rx_data_i              : std_logic_vector(7 downto 0) := (others => '0');
    signal rx_valid_i             : std_logic := '0';
    signal frame_valid_o          : std_logic;
    signal crc_ok_o               : std_logic;
    signal cmd_valid_o            : std_logic;
    signal cmd_o                  : std_logic_vector(7 downto 0);
    signal error_code_o           : std_logic_vector(7 downto 0);
    signal ack_required_o         : std_logic;
    signal nack_required_o        : std_logic;
    signal cmd_motor_stop_all_o   : std_logic;

    procedure send_byte(
        signal clk   : in  std_logic;
        signal data  : out std_logic_vector(7 downto 0);
        signal valid : out std_logic;
        constant value : std_logic_vector(7 downto 0)
    ) is
    begin
        data <= value;
        valid <= '1';
        wait until rising_edge(clk);
        wait for 1 ns;
        valid <= '0';
    end procedure;
begin
    clk_i <= not clk_i after 5 ns;

    dut : entity work.tc_frame_decoder
        port map (
            clk_i                      => clk_i,
            rst_i                      => rst_i,
            rx_data_i                  => rx_data_i,
            rx_valid_i                 => rx_valid_i,
            rx_error_i                 => '0',
            frame_valid_o              => frame_valid_o,
            crc_ok_o                   => crc_ok_o,
            cmd_valid_o                => cmd_valid_o,
            cmd_o                      => cmd_o,
            payload1_o                 => open,
            payload2_o                 => open,
            error_code_o               => error_code_o,
            ack_required_o             => ack_required_o,
            nack_required_o            => nack_required_o,
            data_required_o            => open,
            cmd_motor_set_speed_o       => open,
            cmd_motor_stop_o            => open,
            cmd_motor_stop_all_o        => cmd_motor_stop_all_o,
            cmd_dout_set_o              => open,
            cmd_dout_set_pin_o          => open,
            cmd_din_read_o              => open,
            cmd_adc_read_o              => open,
            cmd_status_get_o            => open,
            cmd_estop_o                 => open,
            cmd_reset_o                 => open
        );

    process
    begin
        wait for 20 ns;
        wait until rising_edge(clk_i);
        rst_i <= '0';

        send_byte(clk_i, rx_data_i, rx_valid_i, x"AA");
        send_byte(clk_i, rx_data_i, rx_valid_i, x"01");
        send_byte(clk_i, rx_data_i, rx_valid_i, x"12");
        send_byte(clk_i, rx_data_i, rx_valid_i, x"6B");

        assert frame_valid_o = '1' severity failure;
        assert crc_ok_o = '1' severity failure;
        assert cmd_valid_o = '1' severity failure;
        assert cmd_o = x"12" severity failure;
        assert error_code_o = x"00" severity failure;
        assert ack_required_o = '1' severity failure;
        assert cmd_motor_stop_all_o = '1' severity failure;

        send_byte(clk_i, rx_data_i, rx_valid_i, x"AA");
        send_byte(clk_i, rx_data_i, rx_valid_i, x"01");
        send_byte(clk_i, rx_data_i, rx_valid_i, x"12");
        send_byte(clk_i, rx_data_i, rx_valid_i, x"00");

        assert frame_valid_o = '1' severity failure;
        assert crqc_ok_o = '0' severity failure;
        assert cmd_valid_o = '0' severity failure;
        assert error_code_o = x"06" severity failure;
        assert nack_required_o = '1' severity failure;
        assert cmd_motor_stop_all_o = '0' severity failure;

        report "All tests passed";
        std.env.stop;
        wait;
    end process;
end architecture;
