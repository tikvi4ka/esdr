library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- ============================================================================
-- TC Command Executor
--
-- Receives decoded command pulses from tc_frame_decoder and executes them
-- by driving register update signals into io_block.
--
-- ESTOP is the highest priority command and must zero all outputs immediately,
-- regardless of any other activity. Wire estop_o to the async reset of io_block.
--
-- All cmd_* inputs are 1-clock pulses from tc_frame_decoder.
-- All reg_* outputs are registered and hold their value until updated.
-- ============================================================================

entity tc_cmd_executor is
    port (
        clk_i      : in  std_logic;
        rst_n_i    : in  std_logic;

        -- Command pulses from tc_frame_decoder (1-clock each)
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

        -- Payload data from tc_frame_decoder (stable after cmd pulse)
        payload1_i : in  std_logic_vector(7 downto 0);
        payload2_i : in  std_logic_vector(7 downto 0);

        -- Register update outputs to io_block
        reg_dig_out_o    : out std_logic_vector(7 downto 0);
        reg_dig_wr_o     : out std_logic;   -- write strobe for dig_out register
        reg_m0_speed_o   : out std_logic_vector(7 downto 0);
        reg_m0_wr_o      : out std_logic;
        reg_m1_speed_o   : out std_logic_vector(7 downto 0);
        reg_m1_wr_o      : out std_logic;

        -- ADC channel select for ADC_READ response
        adc_channel_o    : out std_logic_vector(1 downto 0);

        -- Response triggers to tc_response_encoder (1-clock pulses)
        ack_required_o   : out std_logic;
        nack_required_o  : out std_logic;
        data_required_o  : out std_logic;

        -- ESTOP: async global shutdown signal (active high)
        -- Wire to async reset of io_block and bldc_driver
        estop_o          : out std_logic;

        -- Status flags to io_block status register
        tool_busy_o      : out std_logic;
        estop_active_o   : out std_logic;
        fault_o          : out std_logic
    );
end entity tc_cmd_executor;

architecture rtl of tc_cmd_executor is
begin
    -- TODO: implement command dispatch logic
    -- Hints:
    -- 1. On cmd_estop_i: set estop_o <= '1', zero all outputs immediately
    -- 2. On cmd_reset_i: clear estop_o, clear all registers
    -- 3. On cmd_motor_set_speed_i: payload1=motor_id (0/1), payload2=speed
    --    drive reg_m0_speed_o or reg_m1_speed_o with wr strobe
    -- 4. On cmd_dout_set_i: payload1=bitmask -> reg_dig_out_o
    -- 5. On cmd_dout_set_pin_i: payload1=pin, payload2=value -> set/clear one bit
    -- 6. On cmd_din_read_i / cmd_adc_read_i / cmd_status_get_i: set data_required_o
    -- 7. All motor/IO commands: set ack_required_o
    -- 8. tool_busy_o should be high while processing a command
end architecture rtl;