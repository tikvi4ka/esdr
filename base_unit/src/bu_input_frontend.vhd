library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- ============================================================================
-- Base Unit Input Frontend
--
-- This wrapper connects:
--   UART RX  ->  BU Input Decoder
--
-- Use this as your top-level source for the input side if the team wants one
-- module with the actual serial input pin.
-- ============================================================================

entity bu_input_frontend is
    generic (
        CLOCK_FREQ_HZ : positive := 50_000_000;
        BAUD_RATE     : positive := 115_200
    );
    port (
        clk_i   : in  std_logic;
        rst_i   : in  std_logic;

        -- From RS485 receiver / UART RX line
        uart_rx_i : in  std_logic;

        -- Decoded command outputs
        frame_valid_o      : out std_logic;
        crc_ok_o           : out std_logic;
        cmd_valid_o        : out std_logic;
        cmd_type_o         : out std_logic_vector(7 downto 0);
        seq_id_o           : out std_logic_vector(7 downto 0);
        error_code_o       : out std_logic_vector(7 downto 0);
        ack_required_o     : out std_logic;
        nack_required_o    : out std_logic;
        status_required_o  : out std_logic;

        cmd_start_o        : out std_logic;
        cmd_stop_o         : out std_logic;
        cmd_pause_o        : out std_logic;
        cmd_resume_o       : out std_logic;
        cmd_status_req_o   : out std_logic;
        cmd_reset_error_o  : out std_logic;

        uart_rx_busy_o     : out std_logic;
        uart_framing_err_o : out std_logic
    );
end entity bu_input_frontend;

architecture rtl of bu_input_frontend is

    signal rx_data_s       : std_logic_vector(7 downto 0);
    signal rx_valid_s      : std_logic;
    signal rx_framing_s    : std_logic;

begin

    uart_rx_inst : entity work.uart_rx
        generic map (
            CLOCK_FREQ_HZ => CLOCK_FREQ_HZ,
            BAUD_RATE     => BAUD_RATE
        )
        port map (
            clk_i           => clk_i,
            rst_i           => rst_i,
            uart_rx_i       => uart_rx_i,
            rx_data_o       => rx_data_s,
            rx_valid_o      => rx_valid_s,
            framing_error_o => rx_framing_s,
            busy_o          => uart_rx_busy_o
        );

    uart_framing_err_o <= rx_framing_s;

    decoder_inst : entity work.bu_input_decoder
        port map (
            clk_i              => clk_i,
            rst_i              => rst_i,
            rx_data_i          => rx_data_s,
            rx_valid_i         => rx_valid_s,
            rx_framing_error_i => rx_framing_s,
            frame_valid_o      => frame_valid_o,
            crc_ok_o           => crc_ok_o,
            cmd_valid_o        => cmd_valid_o,
            cmd_type_o         => cmd_type_o,
            seq_id_o           => seq_id_o,
            error_code_o       => error_code_o,
            ack_required_o     => ack_required_o,
            nack_required_o    => nack_required_o,
            status_required_o  => status_required_o,
            cmd_start_o        => cmd_start_o,
            cmd_stop_o         => cmd_stop_o,
            cmd_pause_o        => cmd_pause_o,
            cmd_resume_o       => cmd_resume_o,
            cmd_status_req_o   => cmd_status_req_o,
            cmd_reset_error_o  => cmd_reset_error_o
        );

end architecture rtl;
