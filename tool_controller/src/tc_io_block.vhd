library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- ============================================================================
-- TC IO Block (structural)
--
-- Owns all physical IO registers and instantiates:
--   - ADC_8_bit (x4) for analog inputs
--   - tc_bldc_driver (x2) for brushless motor outputs
--
-- Also assembles the 8-bit status register from live signals.
--
-- Status register bit mapping (from tc_sketch):
--   bit 0: TC_CONNECTED  = '1' (hardwired)
--   bit 1: TOOL_READY    = '1' (hardwired, or gate with fault)
--   bit 2: TOOL_BUSY     = tool_busy_i from cmd_executor
--   bit 3: MOTOR_ACTIVE  = '1' when any motor speed != 0
--   bit 4: IO_ACTIVE     = '1' when any dig_out bit is set
--   bit 5: WARNING       = fault_i (reserved, tie '0' for now)
--   bit 6: FAULT         = fault_i
--   bit 7: ESTOP_ACTIVE  = estop_i
-- ============================================================================

entity tc_io_block is
    port (
        clk_i      : in  std_logic;
        rst_n_i    : in  std_logic;

        -- Async ESTOP override (active high) — zeros all outputs immediately
        estop_i    : in  std_logic;

        -- Register write interface from tc_cmd_executor
        reg_dig_out_i  : in  std_logic_vector(7 downto 0);
        reg_dig_wr_i   : in  std_logic;
        reg_m0_speed_i : in  std_logic_vector(7 downto 0);
        reg_m0_wr_i    : in  std_logic;
        reg_m1_speed_i : in  std_logic_vector(7 downto 0);
        reg_m1_wr_i    : in  std_logic;

        -- Status inputs from tc_cmd_executor
        tool_busy_i    : in  std_logic;
        fault_i        : in  std_logic;

        -- Physical IO ports
        dig_in_i       : in  std_logic_vector(7 downto 0);
        dig_out_o      : out std_logic_vector(7 downto 0);
        analog_in_i    : in  real_vector(3 downto 0);   -- simulation only
        pwm1_a_o       : out std_logic;
        pwm1_b_o       : out std_logic;
        pwm1_c_o       : out std_logic;
        pwm2_a_o       : out std_logic;
        pwm2_b_o       : out std_logic;
        pwm2_c_o       : out std_logic;

        -- Readable data outputs (for DATA responses)
        dig_in_o       : out std_logic_vector(7 downto 0);
        adc_data_o     : out std_logic_vector(7 downto 0);   -- muxed by adc_ch_i
        adc_ch_i       : in  std_logic_vector(1 downto 0);
        status_byte_o  : out std_logic_vector(7 downto 0)
    );
end entity tc_io_block;

architecture structural of tc_io_block is

    -- Internal register signals
    signal reg_dig_out_s  : std_logic_vector(7 downto 0) := (others => '0');
    signal reg_m0_speed_s : std_logic_vector(7 downto 0) := (others => '0');
    signal reg_m1_speed_s : std_logic_vector(7 downto 0) := (others => '0');

    -- ADC outputs
    type adc_array_t is array (0 to 3) of std_logic_vector(7 downto 0);
    signal adc_values_s : adc_array_t;

    -- real_vector type (matches tc_sketch)
    type real_vector is array (natural range <>) of real;

begin
    -- TODO: implement io_block structural body
    -- Hints:
    -- 1. Register update process:
    --    on reg_dig_wr_i: reg_dig_out_s <= reg_dig_out_i
    --    on reg_m0_wr_i:  reg_m0_speed_s <= reg_m0_speed_i
    --    on estop_i: zero all registers immediately (async reset)
    -- 2. Instantiate ADC_8_bit x4:
    --    gen_adc: for i in 0 to 3 generate
    --      adc_inst: entity work.ADC_8_bit port map(analog_in_i(i), adc_values_s(i))
    -- 3. ADC mux: adc_data_o <= adc_values_s(to_integer(unsigned(adc_ch_i)))
    -- 4. Instantiate tc_bldc_driver x2:
    --    motor0: entity work.tc_bldc_driver port map(reg_m0_speed_s, pwm1_a_o, pwm1_b_o, pwm1_c_o, ...)
    --    motor1: entity work.tc_bldc_driver port map(reg_m1_speed_s, pwm2_a_o, pwm2_b_o, pwm2_c_o, ...)
    -- 5. Status byte assembly (see bit mapping in header comment)
    -- 6. dig_in_o <= dig_in_i (direct passthrough for DIN_READ)
    -- 7. dig_out_o <= reg_dig_out_s (unless estop, then zero)

end architecture structural;