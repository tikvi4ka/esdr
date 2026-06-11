library ieee;
  use ieee.std_logic_1164.all;
  use ieee.numeric_std.all;

entity tc_sketch is
  port (
    clk        : in  std_logic;
    rst_n      : in  std_logic;

    i2c_sclk   : in  std_logic;
    i2c_cs_n   : in  std_logic;
    i2c_mosi   : in  std_logic;
    i2c_miso   : out std_logic;

    dig_in     : in  std_logic_vector(7 downto 0);
    dig_out    : out std_logic_vector(7 downto 0);

    analog_in  : in  real_vector(3 downto 0);

    m0_pwm_hi  : out std_logic_vector(2 downto 0);
    m0_pwm_lo  : out std_logic_vector(2 downto 0);
    m1_pwm_hi  : out std_logic_vector(2 downto 0);
    m1_pwm_lo  : out std_logic_vector(2 downto 0)
  );
end entity;

architecture sketch of tc_sketch is

  signal reg_dig_out    : std_logic_vector(7 downto 0) := (others => '0');
  signal reg_m0_speed   : std_logic_vector(7 downto 0) := (others => '0');
  signal reg_m1_speed   : std_logic_vector(7 downto 0) := (others => '0');
  signal reg_motor_ctrl : std_logic_vector(7 downto 0) := (others => '0');
  signal reg_status     : std_logic_vector(7 downto 0) := (others => '0');

  type adc_array is array (3 downto 0) of std_logic_vector(7 downto 0);
  signal adc_value : adc_array;

  constant conversion_time : time := 25 ns;

  function ADC_8b (
    analog_in : real
  ) return std_logic_vector is
    constant max_abs_digital_value : integer := 128;
    variable digitized_signal : integer;
    variable digital_out : std_logic_vector(7 downto 0);
  begin
    digitized_signal := integer(analog_in * 12.8);
    if digitized_signal < -max_abs_digital_value then
      digitized_signal := -max_abs_digital_value;
    elsif digitized_signal > max_abs_digital_value - 1 then
      digitized_signal := max_abs_digital_value - 1;
    end if;
    digital_out := std_logic_vector(
                     to_signed(digitized_signal, digital_out'length));
    return digital_out;
  end ADC_8b;

begin

  gen_adc : for i in 0 to 3 generate
    adc_value(i) <= ADC_8b(analog_in(i))
                    after conversion_time;
  end generate;

  i2c_sketch : process (clk, rst_n)
  begin
    if rst_n = '0' then
      reg_dig_out    <= (others => '0'); -- safe state: all outputs off
      reg_m0_speed   <= (others => '0');
      reg_m1_speed   <= (others => '0');
      reg_motor_ctrl <= (others => '0');
    elsif rising_edge(clk) then
      -- TODO: implement i2c slave state machine to receive commands from BU
      null;
    end if;
  end process;
  i2c_miso <= '0';  -- TODO

  dig_out <= reg_dig_out;

  m0_pwm_hi <= (others => '0');  -- TODO, use reg_m0_speed,
  m0_pwm_lo <= (others => '0');  --       reg_motor_ctrl(0)
  m1_pwm_hi <= (others => '0');  -- TODO, use reg_m1_speed,
  m1_pwm_lo <= (others => '0');  --       reg_motor_ctrl(1)

  reg_status(0) <= '1'; -- TC_CONNECTED
  reg_status(1) <= '1'; -- TOOL_READY
  reg_status(2) <= '0'; -- TOOL_BUSY (TODO)
  reg_status(3) <= reg_motor_ctrl(0) or reg_motor_ctrl(1); -- MOTOR_ACTIVE
  reg_status(4) <= '1' when reg_dig_out /= x"00" else '0'; -- IO_ACTIVE
  reg_status(7 downto 5) <= "000"; -- ESTOP/FAULT/WARN (TODO)

end architecture sketch;