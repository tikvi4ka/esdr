library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- ============================================================================
-- Base Unit Top Level
--
-- This module integrates:
--   - UART Input Frontend (UART RX + Input Decoder)
--   - Sequence Controller (manages command execution and EEPROM)
--   - Output Frontend (Status/ACK/NACK encoding and UART TX)
--
-- Communication Protocol:
--   Frame format: [SOF=0xAA] [LENGTH] [COMMAND] [PAYLOAD] [CRC-8]
--   Baud rate: 115200 bit/s
--   RS485 interface with configurable clock and baud rate
-- ============================================================================

entity base_unit_top is
    generic (
        CLOCK_FREQ_HZ : positive := 50_000_000;  -- System clock frequency
        BAUD_RATE     : positive := 115_200       -- Serial communication baud rate
    );
    port (
        clk_i   : in std_logic;  -- System clock
        rst_i   : in std_logic;  -- Active high asynchronous reset

        -- RS485 UART Interface
        uart_rx_i    : in  std_logic;  -- UART RX line (from RS485 receiver)
        uart_tx_o    : out std_logic;  -- UART TX line (to RS485 driver)
        uart_tx_en_o : out std_logic;  -- RS485 driver enable (active high for TX)

        -- Status outputs
        uart_rx_busy_o     : out std_logic;  -- UART RX is receiving a byte
        uart_tx_busy_o     : out std_logic;  -- UART TX is transmitting
        uart_framing_err_o : out std_logic;  -- UART framing error detected

        -- System state outputs
        sys_state_o        : out std_logic_vector(7 downto 0);  -- Current system state
        active_seq_o       : out std_logic_vector(7 downto 0);  -- Active sequence ID
        error_code_o       : out std_logic_vector(7 downto 0);  -- Error code
        tool_flags_o       : out std_logic_vector(7 downto 0);  -- Tool status flags

        -- Read-back result: valid data from DIN_READ/ADC_READ/STATUS_GET
        read_data_o        : out std_logic_vector(7 downto 0);
        read_valid_o       : out std_logic;  -- 1-cycle pulse

        -- I2C master interface to Tool Controller
        i2c_scl_o          : out std_logic;
        i2c_sda_i          : in  std_logic;
        i2c_sda_drive_o    : out std_logic   -- '0' pulls SDA low, '1' releases it
    );
end entity base_unit_top;

architecture rtl of base_unit_top is

    -- Signals from input frontend (UART RX + Decoder)
    signal frame_valid_s      : std_logic;
    signal crc_ok_s           : std_logic;
    signal cmd_valid_s        : std_logic;
    signal cmd_type_s         : std_logic_vector(7 downto 0);
    signal seq_id_s           : std_logic_vector(7 downto 0);
    signal error_code_s       : std_logic_vector(7 downto 0);
    signal ack_required_s     : std_logic;
    signal nack_required_s    : std_logic;
    signal status_required_s  : std_logic;

    signal cmd_start_s        : std_logic;
    signal cmd_stop_s         : std_logic;
    signal cmd_pause_s        : std_logic;
    signal cmd_resume_s       : std_logic;
    signal cmd_status_req_s   : std_logic;
    signal cmd_reset_error_s  : std_logic;

    -- Signals from sequence controller
    signal send_ack_s         : std_logic;
    signal send_nack_s        : std_logic;
    signal send_status_s      : std_logic;
    signal sys_state_s        : std_logic_vector(7 downto 0);
    signal active_seq_s       : std_logic_vector(7 downto 0);
    signal seq_error_code_s   : std_logic_vector(7 downto 0);
    signal tool_flags_s       : std_logic_vector(7 downto 0);
    signal nack_error_s       : std_logic_vector(7 downto 0);

begin

    -- ========================================================================
    -- Input Frontend: UART RX + Command Decoder
    -- ========================================================================
    input_frontend_inst : entity work.bu_input_frontend
        generic map (
            CLOCK_FREQ_HZ => CLOCK_FREQ_HZ,
            BAUD_RATE     => BAUD_RATE
        )
        port map (
            clk_i              => clk_i,
            rst_i              => rst_i,

            uart_rx_i          => uart_rx_i,

            frame_valid_o      => frame_valid_s,
            crc_ok_o           => crc_ok_s,
            cmd_valid_o        => cmd_valid_s,
            cmd_type_o         => cmd_type_s,
            seq_id_o           => seq_id_s,
            error_code_o       => error_code_s,
            ack_required_o     => ack_required_s,
            nack_required_o    => nack_required_s,
            status_required_o  => status_required_s,

            cmd_start_o        => cmd_start_s,
            cmd_stop_o         => cmd_stop_s,
            cmd_pause_o        => cmd_pause_s,
            cmd_resume_o       => cmd_resume_s,
            cmd_status_req_o   => cmd_status_req_s,
            cmd_reset_error_o  => cmd_reset_error_s,

            uart_rx_busy_o     => uart_rx_busy_o,
            uart_framing_err_o => uart_framing_err_o
        );

    -- ========================================================================
    -- Sequence Controller: Command Processing and EEPROM Management
    -- ========================================================================
    sequence_controller_inst : entity work.bu_sequence_controller
        port map (
            clk_i            => clk_i,
            rst_i            => rst_i,

            cmd_start_i      => cmd_start_s,
            cmd_stop_i       => cmd_stop_s,
            cmd_pause_i      => cmd_pause_s,
            cmd_resume_i     => cmd_resume_s,
            cmd_status_req_i => cmd_status_req_s,

            seq_id_i         => seq_id_s,

            send_ack_o       => send_ack_s,
            send_nack_o      => send_nack_s,
            send_status_o    => send_status_s,

            sys_state_o      => sys_state_s,
            active_seq_o     => active_seq_s,
            error_code_o     => seq_error_code_s,
            tool_flags_o     => tool_flags_s,
            nack_error_o     => nack_error_s,

            read_data_o      => read_data_o,
            read_valid_o     => read_valid_o,

            i2c_scl_o        => i2c_scl_o,
            i2c_sda_i        => i2c_sda_i,
            i2c_sda_drive_o  => i2c_sda_drive_o
        );

    -- ========================================================================
    -- Output Frontend: Status/ACK/NACK Encoding and UART TX
    -- ========================================================================
    output_frontend_inst : entity work.bu_output_frontend
        port map (
            clk_i          => clk_i,
            rst_i          => rst_i,

            send_ack_i     => send_ack_s,
            send_nack_i    => send_nack_s,
            send_status_i  => send_status_s,

            sys_state_i    => sys_state_s,
            active_seq_i   => active_seq_s,
            error_code_i   => seq_error_code_s,
            tool_flags_i   => tool_flags_s,
            nack_error_i   => nack_error_s,

            uart_tx_o      => uart_tx_o,
            tx_en_o        => uart_tx_en_o,
            tx_busy_o      => uart_tx_busy_o
        );

    -- ========================================================================
    -- Output State Signals
    -- ========================================================================
    sys_state_o  <= sys_state_s;
    active_seq_o <= active_seq_s;
    error_code_o <= seq_error_code_s;
    tool_flags_o <= tool_flags_s;

end architecture rtl;