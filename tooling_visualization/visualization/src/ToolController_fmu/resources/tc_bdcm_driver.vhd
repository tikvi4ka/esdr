library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tc_bldc_driver is
    generic (
        PWM_PERIOD : positive := 1000
    );
    port (
        clk_i   : in  std_logic;
        rst_n_i : in  std_logic;
        speed_i : in  std_logic_vector(7 downto 0);
        pwm_a_o : out std_logic;
        pwm_b_o : out std_logic;
        pwm_c_o : out std_logic
    );
end entity tc_bldc_driver;

architecture rtl of tc_bldc_driver is
    type sine_table_t is array (0 to 15) of natural range 0 to 255;

    constant SINE_TABLE : sine_table_t := (
        128, 176, 218, 246, 255, 246, 218, 176,
        128, 79, 37, 9, 0, 9, 37, 79
    );

    signal pwm_counter_s   : natural range 0 to PWM_PERIOD - 1 := 0;
    signal angle_s         : unsigned(7 downto 0) := (others => '0');
    signal magnitude_s     : unsigned(6 downto 0);
    signal phase_a_index_s : natural range 0 to 15;
    signal phase_b_index_s : natural range 0 to 15;
    signal phase_c_index_s : natural range 0 to 15;
    signal duty_a_s        : natural range 0 to PWM_PERIOD;
    signal duty_b_s        : natural range 0 to PWM_PERIOD;
    signal duty_c_s        : natural range 0 to PWM_PERIOD;
begin
    magnitude_s <= unsigned(speed_i(6 downto 0));

    phase_a_index_s <= to_integer(angle_s(7 downto 4));
    phase_b_index_s <= (phase_a_index_s + 5) mod 16;
    phase_c_index_s <= (phase_a_index_s + 11) mod 16;

    duty_a_s <= SINE_TABLE(phase_a_index_s) * PWM_PERIOD / 256;
    duty_b_s <= SINE_TABLE(phase_b_index_s) * PWM_PERIOD / 256;
    duty_c_s <= SINE_TABLE(phase_c_index_s) * PWM_PERIOD / 256;

    process(clk_i, rst_n_i)
    begin
        if rst_n_i = '0' then
            pwm_counter_s <= 0;
            angle_s <= (others => '0');
        elsif rising_edge(clk_i) then
            if magnitude_s = 0 then
                angle_s <= (others => '0');
            end if;

            if pwm_counter_s = PWM_PERIOD - 1 then
                pwm_counter_s <= 0;

                if magnitude_s /= 0 then
                    if speed_i(7) = '0' then
                        angle_s <= angle_s + resize(magnitude_s, angle_s'length);
                    else
                        angle_s <= angle_s - resize(magnitude_s, angle_s'length);
                    end if;
                end if;
            else
                pwm_counter_s <= pwm_counter_s + 1;
            end if;
        end if;
    end process;

    pwm_a_o <= '1' when rst_n_i = '1' and magnitude_s /= 0 and pwm_counter_s < duty_a_s else '0';
    pwm_b_o <= '1' when rst_n_i = '1' and magnitude_s /= 0 and pwm_counter_s < duty_b_s else '0';
    pwm_c_o <= '1' when rst_n_i = '1' and magnitude_s /= 0 and pwm_counter_s < duty_c_s else '0';
end architecture rtl;
