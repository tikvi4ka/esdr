library ieee;
  use ieee.std_logic_1164.all;
  use ieee.numeric_std.all;

type dig_in_array is array (0 to 8) of std_logic_vector(7 downto 0);
type dig_out_array is array (0 to 8) of std_logic_vector(7 downto 0);
type real_vector is array (natural range <>) of real;

entity tc_sketch is
  port (
    clk        : in  std_logic;
    rst_n      : in  std_logic;

    -- SPI definition
    i2c_sda   : in  std_logic;
    i2c_scl   : in  std_logic;

    -- Arrays of input and output 8 bit digital signals
    dig_in     : in  dig_in_array;
    dig_out    : out dig_out_array;
    -- Analog input signal
    analog_in  : in  real_vector(3 downto 0);
    -- PWM output signals
    pwm1_a         : out STD_LOGIC;   
    pwm1_b         : out STD_LOGIC;  
    pwm1_c         : out STD_LOGIC
    pwm2_a         : out STD_LOGIC;   
    pwm2_b         : out STD_LOGIC;   
    pwm2_c         : out STD_LOGIC
  );
end entity;

architecture sketch of tc_sketch is

 -- contants
  constant CMD_MOTOR_SET_SPEED : std_logic_vector(7 downto 0) := x"10";
  constant CMD_MOTOR_STOP      : std_logic_vector(7 downto 0) := x"11";
  constant CMD_MOTOR_STOP_ALL  : std_logic_vector(7 downto 0) := x"12";
  constant CMD_DOUT_SET        : std_logic_vector(7 downto 0) := x"20";
  constant CMD_DOUT_SET_PIN    : std_logic_vector(7 downto 0) := x"21";
  constant CMD_DIN_READ        : std_logic_vector(7 downto 0) := x"30";
  constant CMD_ADC_READ        : std_logic_vector(7 downto 0) := x"40";
  constant CMD_STATUS_GET      : std_logic_vector(7 downto 0) := x"50";
  constant CMD_ESTOP           : std_logic_vector(7 downto 0) := x"51";
  constant CMD_RESET           : std_logic_vector(7 downto 0) := x"52";
  constant ACK            : std_logic_vector(7 downto 0) := x"81";
  constant NACK           : std_logic_vector(7 downto 0) := x"82";
  constant DATA           : std_logic_vector(7 downto 0) := x"83";



  signal reg_dig_out    : std_logic_vector(7 downto 0) := (others => '0');
  signal reg_m0_speed   : std_logic_vector(7 downto 0) := (others => '0');
  signal reg_m1_speed   : std_logic_vector(7 downto 0) := (others => '0');
  signal reg_motor_ctrl : std_logic_vector(7 downto 0) := (others => '0');
  signal reg_status     : std_logic_vector(7 downto 0) := (others => '0');



  type adc_array is array (3 downto 0) of std_logic_vector(7 downto 0);
  signal adc_value : adc_array;

  constant conversion_time : time := 25 ns;

  -- ADC model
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

-- i2c communication
type rx_state_t is (
    WAIT_SOF,
    WAIT_LENGTH,
    WAIT_CMD,
    WAIT_PAYLOAD1,
    WAIT_PAYLOAD2,
    WAIT_CRC
);

signal rx_state : rx_state_t := WAIT_SOF;

signal i2c_shift   : std_logic_vector(7 downto 0) := (others => '0');

signal cmd         : std_logic_vector(7 downto 0) := (others => '0');
signal payload1    : std_logic_vector(7 downto 0) := (others => '0');
signal payload2    : std_logic_vector(7 downto 0) := (others => '0');
signal crc_rx      : std_logic_vector(7 downto 0) := (others => '0');

signal payload_num : std_logic := '0';  -- 0=1 payload, 1=2 payloads

signal bit_count   : integer range 0 to 7 := 0;
signal byte_ready  : std_logic := '0';
i2c_comm : process(clk, rst_n)
begin
    if rst_n = '0' then

        i2c_shift   <= (others => '0');
        cmd         <= (others => '0');
        payload1    <= (others => '0');
        payload2    <= (others => '0');
        crc_rx      <= (others => '0');

        bit_count   <= 0;
        byte_ready  <= '0';

        payload_num <= '0';

        rx_state    <= WAIT_SOF;

    elsif rising_edge(clk) then

    
        -- Byte receiver
  
        i2c_shift <= i2c_shift(6 downto 0) & i2c_sda;

        if bit_count = 7 then
            bit_count  <= 0;
            byte_ready <= '1';
        else
            bit_count  <= bit_count + 1;
            byte_ready <= '0';
        end if;

        -- Protocol decoder
   
        if byte_ready = '1' then

            case rx_state is

                -- AA
        
                when WAIT_SOF =>

                    if i2c_shift = x"AA" then
                        rx_state <= WAIT_LENGTH;
                    end if;

                -- LENGTH
          
                when WAIT_LENGTH =>

                    if i2c_shift = x"01" then
                        payload_num <= '0';
                        rx_state <= WAIT_CMD;

                    elsif i2c_shift = x"02" then
                        payload_num <= '1';
                        rx_state <= WAIT_CMD;

                    else
                        rx_state <= WAIT_SOF;
                    end if;

  
                -- CMD

                when WAIT_CMD =>

                    cmd <= i2c_shift;

                    rx_state <= WAIT_PAYLOAD1;

                -- PAYLOAD 1
             
                when WAIT_PAYLOAD1 =>

                    payload1 <= i2c_shift;

                    if payload_num = '1' then
                        rx_state <= WAIT_PAYLOAD2;
                    else
                        rx_state <= WAIT_CRC;
                    end if;

                -- PAYLOAD 2
          
                when WAIT_PAYLOAD2 =>

                    payload2 <= i2c_shift;

                    rx_state <= WAIT_CRC;

                -- CRC
              
                when WAIT_CRC =>
                    crc_rx <= i2c_shift;
                    rx_state <= WAIT_SOF;     

            end case;

        end if;

    end if;
end process;



  spi_miso <= '0';  -- TODO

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