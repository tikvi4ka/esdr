library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tc_io_block is
    port (
        clk_i          : in  std_logic;
        rst_n_i        : in  std_logic;
        estop_i        : in  std_logic;
        reg_dig_out_i  : in  std_logic_vector(7 downto 0);
        reg_dig_wr_i   : in  std_logic;
        reg_m0_speed_i : in  std_logic_vector(7 downto 0);
        reg_m0_wr_i    : in  std_logic;
        reg_m1_speed_i : in  std_logic_vector(7 downto 0);
        reg_m1_wr_i    : in  std_logic;
        tool_busy_i    : in  std_logic;
        fault_i        : in  std_logic;
        dig_in_i       : in  std_logic_vector(7 downto 0);
        dig_out_o      : out std_logic_vector(7 downto 0);
        analog_in_i    : in  real_vector(3 downto 0);
        pwm1_a_o       : out std_logic;
        pwm1_b_o       : out std_logic;
        pwm1_c_o       : out std_logic;
        pwm2_a_o       : out std_logic;
        pwm2_b_o       : out std_logic;
        pwm2_c_o       : out std_logic;

        -- Commanded speed (0-15), for visualization/telemetry use -
        -- decoded value, not derived from raw PWM commutation.
        motor0_speed_o : out std_logic_vector(7 downto 0);
        motor1_speed_o : out std_logic_vector(7 downto 0);

        dig_in_o       : out std_logic_vector(7 downto 0);
        adc_data_o     : out std_logic_vector(7 downto 0);
        adc_ch_i       : in  std_logic_vector(1 downto 0);
        status_byte_o  : out std_logic_vector(7 downto 0)
    );
end entity tc_io_block;

architecture rtl of tc_io_block is
    type adc_array_t is array (0 to 3) of std_logic_vector(7 downto 0);

    signal reg_dig_out_s  : std_logic_vector(7 downto 0) := (others => '0');
    signal reg_m0_speed_s : std_logic_vector(7 downto 0) := (others => '0');
    signal reg_m1_speed_s : std_logic_vector(7 downto 0) := (others => '0');
    signal adc_values_s   : adc_array_t;
begin
    process(clk_i, rst_n_i, estop_i)
    begin
        if rst_n_i = '0' or estop_i = '1' then
            reg_dig_out_s  <= (others => '0');
            reg_m0_speed_s <= (others => '0');
            reg_m1_speed_s <= (others => '0');
        elsif rising_edge(clk_i) then
            if reg_dig_wr_i = '1' then
                reg_dig_out_s <= reg_dig_out_i;
            end if;

            if reg_m0_wr_i = '1' then
                reg_m0_speed_s <= reg_m0_speed_i;
            end if;

            if reg_m1_wr_i = '1' then
                reg_m1_speed_s <= reg_m1_speed_i;
            end if;
        end if;
    end process;

    gen_adc : for i in 0 to 3 generate
        signal analog_value_s : real range -15.0 to 15.0 := 0.0;
    begin
        analog_value_s <= analog_in_i(i);

        adc_inst : entity work.ADC_8_bit
            port map (
                analog_in   => analog_value_s,
                digital_out => adc_values_s(i)
            );
    end generate;

    motor0 : entity work.tc_bldc_driver
        port map (
            clk_i   => clk_i,
            rst_n_i => rst_n_i,
            speed_i => reg_m0_speed_s,
            pwm_a_o => pwm1_a_o,
            pwm_b_o => pwm1_b_o,
            pwm_c_o => pwm1_c_o
        );

    motor1 : entity work.tc_bldc_driver
        port map (
            clk_i   => clk_i,
            rst_n_i => rst_n_i,
            speed_i => reg_m1_speed_s,
            pwm_a_o => pwm2_a_o,
            pwm_b_o => pwm2_b_o,
            pwm_c_o => pwm2_c_o
        );

    dig_out_o  <= reg_dig_out_s;
    dig_in_o   <= dig_in_i;
    adc_data_o <= adc_values_s(to_integer(unsigned(adc_ch_i)));

    motor0_speed_o <= reg_m0_speed_s;
    motor1_speed_o <= reg_m1_speed_s;

    status_byte_o(0) <= '1';
    status_byte_o(1) <= '1';
    status_byte_o(2) <= tool_busy_i;
    status_byte_o(3) <= '1' when reg_m0_speed_s /= x"00" or
                                 reg_m1_speed_s /= x"00" else '0';
    status_byte_o(4) <= '1' when reg_dig_out_s /= x"00" else '0';
    status_byte_o(5) <= '0';
    status_byte_o(6) <= fault_i;
    status_byte_o(7) <= estop_i;
end architecture rtl;