library ieee;
use ieee.std_logic_1164.all;

entity bu_output_frontend is
    port (
        clk_i : in std_logic;
        rst_i : in std_logic;
		
        --requests from EEPROM
        send_ack_i    : in std_logic;
        send_nack_i   : in std_logic;
        send_status_i : in std_logic;

		--for status and nack later
        sys_state_i   : in std_logic_vector(7 downto 0);
        active_seq_i  : in std_logic_vector(7 downto 0);
        error_code_i  : in std_logic_vector(7 downto 0);
        tool_flags_i  : in std_logic_vector(7 downto 0);
        nack_error_i  : in std_logic_vector(7 downto 0);

        uart_tx_o     : out std_logic; --serial
        tx_en_o       : out std_logic; --MAX485 driver enable
        tx_busy_o     : out std_logic
    );
end entity;

architecture rtl of bu_output_frontend is
begin

    uart_tx_inst : entity work.uart_tx
    port map(
        clk         => clk_i,
        rst         => rst_i,

        send_ack    => send_ack_i,
        send_nack   => send_nack_i,
        send_status => send_status_i,

        sys_state   => sys_state_i,
        active_seq  => active_seq_i,
        error_code  => error_code_i,
        tool_flags  => tool_flags_i,
        nack_error  => nack_error_i,

        tx_pin      => uart_tx_o,
        tx_en       => tx_en_o,
        tx_busy     => tx_busy_o
    );

end architecture;