library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity bu_sequence_controller is
    port(
        clk_i : in std_logic;
        rst_i : in std_logic;

        cmd_start_i      : in std_logic;
        cmd_stop_i       : in std_logic;
        cmd_pause_i      : in std_logic;
        cmd_resume_i     : in std_logic;
        cmd_status_req_i : in std_logic;

        seq_id_i         : in std_logic_vector(7 downto 0);

        send_ack_o       : out std_logic;
        send_nack_o      : out std_logic;
        send_status_o    : out std_logic;

        sys_state_o      : out std_logic_vector(7 downto 0);
        active_seq_o     : out std_logic_vector(7 downto 0);
        error_code_o     : out std_logic_vector(7 downto 0);
        tool_flags_o     : out std_logic_vector(7 downto 0);
        nack_error_o     : out std_logic_vector(7 downto 0)
    );
end entity;

architecture rtl of bu_sequence_controller is

    signal instruction_s : std_logic_vector(15 downto 0);
    signal valid_s       : std_logic;

begin

    eeprom_inst : entity work.eeprom_controller
    port map(
        clk        => clk_i,
        rst        => rst_i,
        start_read => cmd_start_i,
        address    => seq_id_i,
        data_out   => instruction_s,
        data_valid => valid_s
    );

    process(clk_i)
    begin
        if rising_edge(clk_i) then

            send_ack_o    <= '0';
            send_nack_o   <= '0';
            send_status_o <= '0';

            if rst_i = '1' then

                sys_state_o   <= x"00";
                active_seq_o  <= x"00";
                error_code_o  <= x"00";
                tool_flags_o  <= x"00";
                nack_error_o  <= x"00";

            else

                if cmd_start_i = '1' then
                    active_seq_o <= seq_id_i;
                    sys_state_o  <= x"01";
                end if;

                if valid_s = '1' then
                    send_ack_o <= '1';
                end if;

                if cmd_stop_i = '1' then
                    sys_state_o <= x"00";
                    send_ack_o <= '1';
                end if;

                if cmd_pause_i = '1' then
                    sys_state_o <= x"02";
                    send_ack_o <= '1';
                end if;

                if cmd_resume_i = '1' then
                    sys_state_o <= x"01";
                    send_ack_o <= '1';
                end if;

                if cmd_status_req_i = '1' then
                    send_status_o <= '1';
                end if;

            end if;

        end if;
    end process;

end architecture;