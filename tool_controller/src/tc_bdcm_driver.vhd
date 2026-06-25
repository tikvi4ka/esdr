library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- ============================================================================
-- TC BLDC Driver
--
-- Converts an 8-bit speed register into 3-phase sinusoidal PWM outputs
-- for a brushless DC motor.
--
-- Speed register:
--   0x00        = motor stopped (all outputs low)
--   0x01..0x7F  = forward, speed proportional to value
--   0x80..0xFF  = reverse, speed proportional to (value - 0x80)
--                 (or define as unsigned and use a direction bit — your choice)
--
-- 3-phase PWM:
--   The three phases (A, B, C) are 120 degrees apart.
--   Each phase output is a PWM signal whose duty cycle follows a sine wave.
--   At any moment: phase_A + phase_B + phase_C = constant (balanced 3-phase).
--
-- PWM frequency: set by PWM_PERIOD generic (in clock cycles).
-- Sine table: implement as a ROM lookup (256 entries, 8-bit values).
--
-- ============================================================================

entity tc_bldc_driver is
    generic (
        PWM_PERIOD : positive := 1000   -- PWM period in clock cycles
                                        -- e.g. 50MHz / 1000 = 50kHz PWM
    );
    port (
        clk_i      : in  std_logic;
        rst_n_i    : in  std_logic;

        -- Speed register from io_block (updated by cmd_executor)
        speed_i    : in  std_logic_vector(7 downto 0);

        -- 3-phase PWM outputs
        pwm_a_o    : out std_logic;
        pwm_b_o    : out std_logic;
        pwm_c_o    : out std_logic
    );
end entity tc_bldc_driver;

architecture rtl of tc_bldc_driver is
begin
    -- TODO: implement BLDC driver
    -- Hints:
    -- 1. If speed_i = 0x00: pwm_a_o <= '0'; pwm_b_o <= '0'; pwm_c_o <= '0'; return
    -- 2. Electrical angle counter: counts 0..255 (one full electrical cycle)
    --    increment rate proportional to speed_i value
    --    faster speed = increment more per PWM period
    -- 3. Sine lookup ROM: 256 x 8-bit values representing one full sine cycle
    --    sine_rom(i) = integer(127.5 + 127.5 * sin(2*pi*i/256))
    --    Phase A angle = electrical_angle
    --    Phase B angle = electrical_angle + 85  (256/3 = 85.3 ~ 120 degrees)
    --    Phase C angle = electrical_angle + 171 (256*2/3 = 170.7 ~ 240 degrees)
    -- 4. PWM generation per phase:
    --    counter counts 0..PWM_PERIOD-1
    --    pwm_x_o <= '1' when counter < sine_rom(phase_x_angle) else '0'
    -- 5. For reverse direction: reverse the angle increment direction
    --    (subtract instead of add each cycle)
    -- 6. Speed scaling: use the upper 7 bits of speed_i as magnitude,
    --    bit 7 (or a separate signal) as direction

end architecture rtl;