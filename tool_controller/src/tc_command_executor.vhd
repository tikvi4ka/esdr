library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tc_cmd_executor is
    port (
        clk_i      : in  std_logic;
        rst_n_i    : in  std_logic;

        cmd_valid_i           : in  std_logic;
        cmd_motor_set_speed_i : in  std_logic;
        cmd_motor_stop_i      : in  std_logic;
        cmd_motor_stop_all_i  : in  std_logic;
        cmd_dout_set_i        : in  std_logic;
        cmd_dout_set_pin_i    : in  std_logic;
        cmd_din_read_i        : in  std_logic;
        cmd_adc_read_i        : in  std_logic;
        cmd_status_get_i      : in  std_logic;
        cmd_estop_i           : in  std_logic;
        cmd_reset_i           : in  std_logic;

        payload1_i : in  std_logic_vector(7 downto 0);
        payload2_i : in  std_logic_vector(7 downto 0);

        reg_dig_out_o  : out std_logic_vector(7 downto 0);
        reg_dig_wr_o   : out std_logic;
        reg_m0_speed_o : out std_logic_vector(7 downto 0);
        reg_m0_wr_o    : out std_logic;
        reg_m1_speed_o : out std_logic_vector(7 downto 0);
        reg_m1_wr_o    : out std_logic;

        adc_channel_o : out std_logic_vector(1 downto 0);

        ack_required_o  : out std_logic;
        nack_required_o : out std_logic;
        data_required_o : out std_logic;
        error_code_o    : out std_logic_vector(7 downto 0);

        estop_o        : out std_logic;
        tool_busy_o    : out std_logic;
        estop_active_o : out std_logic;
        fault_o        : out std_logic
    );
end entity tc_cmd_executor;

architecture rtl of tc_cmd_executor is
    constant C_ERR_NONE        : std_logic_vector(7 downto 0) := x"00";
    constant C_ERR_INVALID_CMD : std_logic_vector(7 downto 0) := x"01";
    constant C_ERR_ESTOP       : std_logic_vector(7 downto 0) := x"07";

    signal reg_dig_out_s  : std_logic_vector(7 downto 0) := (others => '0');
    signal reg_m0_speed_s : std_logic_vector(7 downto 0) := (others => '0');
    signal reg_m1_speed_s : std_logic_vector(7 downto 0) := (others => '0');
    signal estop_s        : std_logic := '0';
    signal fault_s        : std_logic := '0';
begin
    reg_dig_out_o  <= reg_dig_out_s;
    reg_m0_speed_o <= reg_m0_speed_s;
    reg_m1_speed_o <= reg_m1_speed_s;
    estop_o        <= estop_s;
    estop_active_o <= estop_s;
    fault_o        <= fault_s;

    process(clk_i, rst_n_i)
        variable pin_v : integer range 0 to 7;
    begin
        if rst_n_i = '0' then
            reg_dig_out_s  <= (others => '0');
            reg_m0_speed_s <= (others => '0');
            reg_m1_speed_s <= (others => '0');
            reg_dig_wr_o   <= '0';
            reg_m0_wr_o    <= '0';
            reg_m1_wr_o    <= '0';
            adc_channel_o  <= (others => '0');
            ack_required_o  <= '0';
            nack_required_o <= '0';
            data_required_o <= '0';
            error_code_o    <= C_ERR_NONE;
            estop_s         <= '0';
            tool_busy_o     <= '0';
            fault_s         <= '0';
        elsif rising_edge(clk_i) then
            reg_dig_wr_o    <= '0';
            reg_m0_wr_o     <= '0';
            reg_m1_wr_o     <= '0';
            ack_required_o  <= '0';
            nack_required_o <= '0';
            data_required_o <= '0';
            error_code_o    <= C_ERR_NONE;
            tool_busy_o     <= '0';

            if cmd_valid_i = '1' then
                tool_busy_o <= '1';

                if cmd_estop_i = '1' then
                    reg_dig_out_s  <= (others => '0');
                    reg_m0_speed_s <= (others => '0');
                    reg_m1_speed_s <= (others => '0');
                    reg_dig_wr_o   <= '1';
                    reg_m0_wr_o    <= '1';
                    reg_m1_wr_o    <= '1';
                    estop_s        <= '1';
                    ack_required_o <= '1';

                elsif cmd_reset_i = '1' then
                    reg_dig_out_s  <= (others => '0');
                    reg_m0_speed_s <= (others => '0');
                    reg_m1_speed_s <= (others => '0');
                    reg_dig_wr_o   <= '1';
                    reg_m0_wr_o    <= '1';
                    reg_m1_wr_o    <= '1';
                    estop_s        <= '0';
                    fault_s        <= '0';
                    ack_required_o <= '1';

                elsif estop_s = '1' then
                    nack_required_o <= '1';
                    error_code_o    <= C_ERR_ESTOP;

                elsif cmd_motor_set_speed_i = '1' then
                    if payload1_i = x"00" then
                        reg_m0_speed_s <= payload2_i;
                        reg_m0_wr_o    <= '1';
                        ack_required_o <= '1';
                    elsif payload1_i = x"01" then
                        reg_m1_speed_s <= payload2_i;
                        reg_m1_wr_o    <= '1';
                        ack_required_o <= '1';
                    else
                        nack_required_o <= '1';
                        error_code_o    <= C_ERR_INVALID_CMD;
                        fault_s         <= '1';
                    end if;

                elsif cmd_motor_stop_i = '1' then
                    if payload1_i = x"00" then
                        reg_m0_speed_s <= (others => '0');
                        reg_m0_wr_o    <= '1';
                        ack_required_o <= '1';
                    elsif payload1_i = x"01" then
                        reg_m1_speed_s <= (others => '0');
                        reg_m1_wr_o    <= '1';
                        ack_required_o <= '1';
                    else
                        nack_required_o <= '1';
                        error_code_o    <= C_ERR_INVALID_CMD;
                        fault_s         <= '1';
                    end if;

                elsif cmd_motor_stop_all_i = '1' then
                    reg_m0_speed_s <= (others => '0');
                    reg_m1_speed_s <= (others => '0');
                    reg_m0_wr_o    <= '1';
                    reg_m1_wr_o    <= '1';
                    ack_required_o <= '1';

                elsif cmd_dout_set_i = '1' then
                    reg_dig_out_s  <= payload1_i;
                    reg_dig_wr_o   <= '1';
                    ack_required_o <= '1';

                elsif cmd_dout_set_pin_i = '1' then
                    if unsigned(payload1_i) <= 7 and
                       (payload2_i = x"00" or payload2_i = x"01") then
                        pin_v := to_integer(unsigned(payload1_i));
                        reg_dig_out_s(pin_v) <= payload2_i(0);
                        reg_dig_wr_o         <= '1';
                        ack_required_o       <= '1';
                    else
                        nack_required_o <= '1';
                        error_code_o    <= C_ERR_INVALID_CMD;
                        fault_s         <= '1';
                    end if;

                elsif cmd_din_read_i = '1' then
                    data_required_o <= '1';

                elsif cmd_adc_read_i = '1' then
                    if unsigned(payload1_i) <= 3 then
                        adc_channel_o  <= payload1_i(1 downto 0);
                        data_required_o <= '1';
                    else
                        nack_required_o <= '1';
                        error_code_o    <= C_ERR_INVALID_CMD;
                        fault_s         <= '1';
                    end if;

                elsif cmd_status_get_i = '1' then
                    data_required_o <= '1';

                else
                    nack_required_o <= '1';
                    error_code_o    <= C_ERR_INVALID_CMD;
                    fault_s         <= '1';
                end if;
            end if;
        end if;
    end process;
end architecture rtl;
