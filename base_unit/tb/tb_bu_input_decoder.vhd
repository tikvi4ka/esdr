library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tb_bu_input_decoder is
end entity;

architecture sim of tb_bu_input_decoder is

    component bu_input_decoder
        port (
            clk_i               : in std_logic;
            rst_i               : in std_logic;

            rx_data_i           : in std_logic_vector(7 downto 0);
            rx_valid_i          : in std_logic;
            rx_framing_error_i  : in std_logic;

            frame_valid_o       : out std_logic;
            crc_ok_o            : out std_logic;
            cmd_valid_o         : out std_logic;
            cmd_type_o          : out std_logic_vector(7 downto 0);
            seq_id_o            : out std_logic_vector(7 downto 0);
            error_code_o        : out std_logic_vector(7 downto 0);
            ack_required_o      : out std_logic;
            nack_required_o     : out std_logic;
            status_required_o   : out std_logic;

            cmd_start_o         : out std_logic;
            cmd_stop_o          : out std_logic;
            cmd_pause_o         : out std_logic;
            cmd_resume_o        : out std_logic;
            cmd_status_req_o    : out std_logic;
            cmd_reset_error_o   : out std_logic
        );
    end component;

    signal clk_i              : std_logic := '0';
    signal rst_i              : std_logic := '1';

    signal rx_data_i          : std_logic_vector(7 downto 0) := (others => '0');
    signal rx_valid_i         : std_logic := '0';
    signal rx_framing_error_i : std_logic := '0';

    signal frame_valid_o      : std_logic;
    signal crc_ok_o           : std_logic;
    signal cmd_valid_o        : std_logic;
    signal cmd_type_o         : std_logic_vector(7 downto 0);
    signal seq_id_o           : std_logic_vector(7 downto 0);
    signal error_code_o       : std_logic_vector(7 downto 0);
    signal ack_required_o     : std_logic;
    signal nack_required_o    : std_logic;
    signal status_required_o  : std_logic;

    signal cmd_start_o        : std_logic;
    signal cmd_stop_o         : std_logic;
    signal cmd_pause_o        : std_logic;
    signal cmd_resume_o       : std_logic;
    signal cmd_status_req_o   : std_logic;
    signal cmd_reset_error_o  : std_logic;

begin

    uut: bu_input_decoder
    port map (
        clk_i => clk_i,
        rst_i => rst_i,

        rx_data_i => rx_data_i,
        rx_valid_i => rx_valid_i,
        rx_framing_error_i => rx_framing_error_i,

        frame_valid_o => frame_valid_o,
        crc_ok_o => crc_ok_o,
        cmd_valid_o => cmd_valid_o,
        cmd_type_o => cmd_type_o,
        seq_id_o => seq_id_o,
        error_code_o => error_code_o,
        ack_required_o => ack_required_o,
        nack_required_o => nack_required_o,
        status_required_o => status_required_o,

        cmd_start_o => cmd_start_o,
        cmd_stop_o => cmd_stop_o,
        cmd_pause_o => cmd_pause_o,
        cmd_resume_o => cmd_resume_o,
        cmd_status_req_o => cmd_status_req_o,
        cmd_reset_error_o => cmd_reset_error_o
    );

    -- Clock generation (10 ns period)
    clk_i <= not clk_i after 5 ns;

    stimulus: process
    begin

        -- Reset
        wait for 20 ns;
        rst_i <= '0';

        -- Test 1: START command
        -- SOF = AA
        rx_data_i <= x"AA";
        rx_valid_i <= '1';
        wait for 10 ns;

        -- LENGTH = 02
        rx_data_i <= x"02";
        wait for 10 ns;

        -- COMMAND = 01 (START)
        rx_data_i <= x"01";
        wait for 10 ns;

        -- PAYLOAD (sequence id)
        rx_data_i <= x"05";
        wait for 10 ns;

        -- Dummy CRC for now
        rx_data_i <= x"D8";
        wait for 10 ns;

        rx_valid_i <= '0';

        -- Wait
        wait for 50 ns;

        -- Test 2: STOP command
        rx_valid_i <= '1';

        rx_data_i <= x"AA";
        wait for 10 ns;

        rx_data_i <= x"01";
        wait for 10 ns;

        rx_data_i <= x"02";
        wait for 10 ns;

        rx_data_i <= x"1B";
        wait for 10 ns;

        rx_valid_i <= '0';

        wait for 50 ns;

        -- Test 3: Framing error
        rx_framing_error_i <= '1';
        wait for 20 ns;
        rx_framing_error_i <= '0';

        wait;

    end process;

end architecture;