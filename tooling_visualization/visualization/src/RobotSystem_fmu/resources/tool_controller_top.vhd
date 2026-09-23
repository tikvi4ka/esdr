library ieee;
use ieee.std_logic_1164.all;
use work.i2c_pkg.all;

entity tool_controller_top is
    generic (
        I2C_ADDRESS : std_logic_vector(6 downto 0) := "1000010"
    );
    port (
        clk_i             : in  std_logic;
        rst_n_i           : in  std_logic;
        i2c_scl_i         : in  std_logic;
        i2c_sda_i         : in  std_logic;
        i2c_sda_drive_o   : out std_logic;
        dig_in_i          : in  std_logic_vector(7 downto 0);
        dig_out_o         : out std_logic_vector(7 downto 0);
        analog_in_i       : in  real_vector(3 downto 0);
        pwm1_a_o          : out std_logic;
        pwm1_b_o          : out std_logic;
        pwm1_c_o          : out std_logic;
        pwm2_a_o          : out std_logic;
        pwm2_b_o          : out std_logic;
        pwm2_c_o          : out std_logic;

        -- Commanded motor speed (0-15), for visualization/telemetry -
        -- decoded value, not derived from raw PWM commutation.
        motor0_speed_o    : out std_logic_vector(7 downto 0);
        motor1_speed_o    : out std_logic_vector(7 downto 0)
    );
end entity tool_controller_top;

architecture rtl of tool_controller_top is
    signal rx_sda_drive_s : std_logic;
    signal tx_sda_drive_s : std_logic;
    signal rx_data_s      : std_logic_vector(7 downto 0);
    signal rx_valid_s     : std_logic;

    signal decoder_rst_s       : std_logic;
    signal decoder_crc_ok_s    : std_logic;
    signal decoder_cmd_valid_s : std_logic;
    signal executor_cmd_valid_s : std_logic;
    signal decoded_cmd_s       : std_logic_vector(7 downto 0);
    signal payload1_s          : std_logic_vector(7 downto 0);
    signal payload2_s          : std_logic_vector(7 downto 0);
    signal decoder_error_s     : std_logic_vector(7 downto 0);
    signal decoder_nack_s      : std_logic;

    signal cmd_motor_set_speed_s : std_logic;
    signal cmd_motor_stop_s      : std_logic;
    signal cmd_motor_stop_all_s  : std_logic;
    signal cmd_dout_set_s        : std_logic;
    signal cmd_dout_set_pin_s    : std_logic;
    signal cmd_din_read_s        : std_logic;
    signal cmd_adc_read_s        : std_logic;
    signal cmd_status_get_s      : std_logic;
    signal cmd_estop_s           : std_logic;
    signal cmd_reset_s           : std_logic;

    signal reg_dig_out_s  : std_logic_vector(7 downto 0);
    signal reg_dig_wr_s   : std_logic;
    signal reg_m0_speed_s : std_logic_vector(7 downto 0);
    signal reg_m0_wr_s    : std_logic;
    signal reg_m1_speed_s : std_logic_vector(7 downto 0);
    signal reg_m1_wr_s    : std_logic;
    signal adc_channel_s  : std_logic_vector(1 downto 0);
    signal executor_ack_s   : std_logic;
    signal executor_nack_s  : std_logic;
    signal executor_data_s  : std_logic;
    signal executor_error_s : std_logic_vector(7 downto 0);
    signal estop_s           : std_logic;
    signal tool_busy_s       : std_logic;
    signal fault_s           : std_logic;

    signal dig_in_data_s  : std_logic_vector(7 downto 0);
    signal adc_data_s     : std_logic_vector(7 downto 0);
    signal status_byte_s  : std_logic_vector(7 downto 0);

    signal response_nack_s      : std_logic;
    signal response_error_s     : std_logic_vector(7 downto 0);
    signal response_data_byte_s : std_logic_vector(7 downto 0);
    signal response_frame_s     : frame_t;
    signal response_len_s       : integer range 0 to 8;
begin
    decoder_rst_s        <= not rst_n_i;
    executor_cmd_valid_s <= decoder_cmd_valid_s and decoder_crc_ok_s;
    i2c_sda_drive_o      <= rx_sda_drive_s and tx_sda_drive_s;

    response_nack_s  <= decoder_nack_s or executor_nack_s;
    response_error_s <= decoder_error_s when decoder_nack_s = '1'
                        else executor_error_s;

    with decoded_cmd_s select
        response_data_byte_s <=
            dig_in_data_s when x"30",
            adc_data_s    when x"40",
            status_byte_s when x"50",
            x"00"         when others;

    i2c_rx_inst : entity work.tc_i2c_rx
        generic map (
            I2C_ADDRESS => I2C_ADDRESS
        )
        port map (
            clk_i       => clk_i,
            rst_n_i     => rst_n_i,
            scl_i       => i2c_scl_i,
            sda_i       => i2c_sda_i,
            sda_drive_o => rx_sda_drive_s,
            rx_data_o   => rx_data_s,
            rx_valid_o  => rx_valid_s,
            busy_o      => open,
            error_o     => open
        );

    frame_decoder_inst : entity work.tc_frame_decoder
        port map (
            clk_i                    => clk_i,
            rst_i                    => decoder_rst_s,
            rx_data_i                => rx_data_s,
            rx_valid_i               => rx_valid_s,
            rx_error_i               => '0',
            frame_valid_o            => open,
            crc_ok_o                 => decoder_crc_ok_s,
            cmd_valid_o              => decoder_cmd_valid_s,
            cmd_o                    => decoded_cmd_s,
            payload1_o               => payload1_s,
            payload2_o               => payload2_s,
            error_code_o             => decoder_error_s,
            ack_required_o           => open,
            nack_required_o          => decoder_nack_s,
            data_required_o          => open,
            cmd_motor_set_speed_o    => cmd_motor_set_speed_s,
            cmd_motor_stop_o         => cmd_motor_stop_s,
            cmd_motor_stop_all_o     => cmd_motor_stop_all_s,
            cmd_dout_set_o           => cmd_dout_set_s,
            cmd_dout_set_pin_o       => cmd_dout_set_pin_s,
            cmd_din_read_o           => cmd_din_read_s,
            cmd_adc_read_o           => cmd_adc_read_s,
            cmd_status_get_o         => cmd_status_get_s,
            cmd_estop_o              => cmd_estop_s,
            cmd_reset_o              => cmd_reset_s
        );

    command_executor_inst : entity work.tc_cmd_executor
        port map (
            clk_i                    => clk_i,
            rst_n_i                  => rst_n_i,
            cmd_valid_i              => executor_cmd_valid_s,
            cmd_motor_set_speed_i    => cmd_motor_set_speed_s,
            cmd_motor_stop_i         => cmd_motor_stop_s,
            cmd_motor_stop_all_i     => cmd_motor_stop_all_s,
            cmd_dout_set_i           => cmd_dout_set_s,
            cmd_dout_set_pin_i       => cmd_dout_set_pin_s,
            cmd_din_read_i           => cmd_din_read_s,
            cmd_adc_read_i           => cmd_adc_read_s,
            cmd_status_get_i         => cmd_status_get_s,
            cmd_estop_i              => cmd_estop_s,
            cmd_reset_i              => cmd_reset_s,
            payload1_i               => payload1_s,
            payload2_i               => payload2_s,
            reg_dig_out_o            => reg_dig_out_s,
            reg_dig_wr_o             => reg_dig_wr_s,
            reg_m0_speed_o           => reg_m0_speed_s,
            reg_m0_wr_o              => reg_m0_wr_s,
            reg_m1_speed_o           => reg_m1_speed_s,
            reg_m1_wr_o              => reg_m1_wr_s,
            adc_channel_o            => adc_channel_s,
            ack_required_o           => executor_ack_s,
            nack_required_o          => executor_nack_s,
            data_required_o          => executor_data_s,
            error_code_o             => executor_error_s,
            estop_o                  => estop_s,
            tool_busy_o              => tool_busy_s,
            estop_active_o           => open,
            fault_o                  => fault_s
        );

    io_block_inst : entity work.tc_io_block
        port map (
            clk_i          => clk_i,
            rst_n_i        => rst_n_i,
            estop_i        => estop_s,
            reg_dig_out_i  => reg_dig_out_s,
            reg_dig_wr_i   => reg_dig_wr_s,
            reg_m0_speed_i => reg_m0_speed_s,
            reg_m0_wr_i    => reg_m0_wr_s,
            reg_m1_speed_i => reg_m1_speed_s,
            reg_m1_wr_i    => reg_m1_wr_s,
            tool_busy_i    => tool_busy_s,
            fault_i        => fault_s,
            dig_in_i       => dig_in_i,
            dig_out_o      => dig_out_o,
            analog_in_i    => analog_in_i,
            pwm1_a_o       => pwm1_a_o,
            pwm1_b_o       => pwm1_b_o,
            pwm1_c_o       => pwm1_c_o,
            pwm2_a_o       => pwm2_a_o,
            pwm2_b_o       => pwm2_b_o,
            pwm2_c_o       => pwm2_c_o,
            motor0_speed_o => motor0_speed_o,
            motor1_speed_o => motor1_speed_o,
            dig_in_o       => dig_in_data_s,
            adc_data_o     => adc_data_s,
            adc_ch_i       => adc_channel_s,
            status_byte_o  => status_byte_s
        );

    response_encoder_inst : entity work.tc_response_encoder
        port map (
            clk_i          => clk_i,
            rst_n_i        => rst_n_i,
            ack_i          => executor_ack_s,
            nack_i         => response_nack_s,
            data_i         => executor_data_s,
            error_code_i   => response_error_s,
            data_byte_i    => response_data_byte_s,
            frame_data_o   => response_frame_s,
            frame_len_o    => response_len_s,
            frame_ready_o  => open
        );

    i2c_tx_inst : entity work.tc_i2c_tx
        generic map (
            I2C_ADDRESS => I2C_ADDRESS
        )
        port map (
            clk_i        => clk_i,
            rst_n_i      => rst_n_i,
            scl_i        => i2c_scl_i,
            sda_i        => i2c_sda_i,
            sda_drive_o  => tx_sda_drive_s,
            frame_data_i => response_frame_s,
            frame_len_i  => response_len_s,
            busy_o       => open,
            done_o       => open,
            ack_error_o  => open
        );
end architecture rtl;