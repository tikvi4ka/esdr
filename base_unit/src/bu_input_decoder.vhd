library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- ============================================================================
-- Base Unit Input Decoder
--
-- Takes received UART bytes and decodes Robot Controller command frames:
--   [SOF] [LENGTH] [COMMAND] [PAYLOAD] [CRC]
--
-- SOF    = 0xAA
-- CRC-8 = calculated over LENGTH, COMMAND and PAYLOAD only
--
-- Supported Robot Controller commands:
--   0x01 START        payload: sequence id, length = 0x02
--   0x02 STOP         no payload,          length = 0x01
--   0x03 PAUSE        no payload,          length = 0x01
--   0x04 RESUME       no payload,          length = 0x01
--   0x10 STATUS_REQ   no payload,          length = 0x01
--   0x20 RESET_ERROR  no payload,          length = 0x01
--
-- Output signals are one-clock pulses when a complete frame was received.
-- ============================================================================

entity bu_input_decoder is
    port (
        clk_i   : in  std_logic;
        rst_i   : in  std_logic;

        -- Byte stream from UART RX
        rx_data_i          : in  std_logic_vector(7 downto 0);
        rx_valid_i         : in  std_logic;
        rx_framing_error_i : in  std_logic;

        -- Signals agreed with the output encoder / EPROM decoder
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
        cmd_reset_error_o  : out std_logic
    );
end entity bu_input_decoder;

architecture rtl of bu_input_decoder is

    constant C_SOF : std_logic_vector(7 downto 0) := x"AA";

    -- Robot Controller command codes
    constant C_CMD_START       : std_logic_vector(7 downto 0) := x"01";
    constant C_CMD_STOP        : std_logic_vector(7 downto 0) := x"02";
    constant C_CMD_PAUSE       : std_logic_vector(7 downto 0) := x"03";
    constant C_CMD_RESUME      : std_logic_vector(7 downto 0) := x"04";
    constant C_CMD_STATUS_REQ  : std_logic_vector(7 downto 0) := x"10";
    constant C_CMD_RESET_ERROR : std_logic_vector(7 downto 0) := x"20";

    -- Error codes from the Robot Controller Interface Specification
    constant C_ERR_NONE        : std_logic_vector(7 downto 0) := x"00";
    constant C_ERR_INVALID_CMD : std_logic_vector(7 downto 0) := x"01";
    constant C_ERR_COMM        : std_logic_vector(7 downto 0) := x"04";
    constant C_ERR_CRC         : std_logic_vector(7 downto 0) := x"06";

    -- Length means number of bytes from COMMAND to payload end.
    -- For current Robot Controller commands max length is 2.
    constant C_MAX_LENGTH : integer := 2;

    type state_t is (
        S_WAIT_SOF,
        S_GET_LENGTH,
        S_GET_COMMAND,
        S_GET_PAYLOAD,
        S_GET_CRC
    );

    type payload_array_t is array (0 to C_MAX_LENGTH - 2) of std_logic_vector(7 downto 0);

    signal state_s         : state_t := S_WAIT_SOF;
    signal length_s        : integer range 0 to C_MAX_LENGTH := 0;
    signal command_s       : std_logic_vector(7 downto 0) := (others => '0');
    signal payload_s       : payload_array_t := (others => (others => '0'));
    signal payload_index_s : integer range 0 to C_MAX_LENGTH - 1 := 0;
    signal crc_calc_s      : std_logic_vector(7 downto 0) := (others => '0');

    -- ------------------------------------------------------------------------
    -- CRC-8 helper
    -- Polynomial: x^8 + x^2 + x + 1 = 0x07, init value = 0x00.
    -- Must match the output encoder and Robot Controller.
    -- ------------------------------------------------------------------------
    function crc8_update(
        crc_in  : std_logic_vector(7 downto 0);
        data_in : std_logic_vector(7 downto 0)
    ) return std_logic_vector is
        variable crc_v : unsigned(7 downto 0);
    begin
        crc_v := unsigned(crc_in xor data_in);

        for i in 0 to 7 loop
            if crc_v(7) = '1' then
                crc_v := (crc_v(6 downto 0) & '0') xor to_unsigned(7, 8);
            else
                crc_v := crc_v(6 downto 0) & '0';
            end if;
        end loop;

        return std_logic_vector(crc_v);
    end function;

    function command_and_length_valid(
        command_v : std_logic_vector(7 downto 0);
        length_v  : integer
    ) return boolean is
    begin
        case command_v is
            when C_CMD_START =>
                return length_v = 2;

            when C_CMD_STOP | C_CMD_PAUSE | C_CMD_RESUME |
                 C_CMD_STATUS_REQ | C_CMD_RESET_ERROR =>
                return length_v = 1;

            when others =>
                return false;
        end case;
    end function;

begin

    decoder_p : process(clk_i)
        variable next_crc_v  : std_logic_vector(7 downto 0);
        variable crc_ok_v    : boolean;
        variable cmd_ok_v    : boolean;
    begin
        if rising_edge(clk_i) then

            -- Default: all event outputs are 1-clock pulses.
            frame_valid_o     <= '0';
            crc_ok_o          <= '0';
            cmd_valid_o       <= '0';
            ack_required_o    <= '0';
            nack_required_o   <= '0';
            status_required_o <= '0';
            cmd_start_o       <= '0';
            cmd_stop_o        <= '0';
            cmd_pause_o       <= '0';
            cmd_resume_o      <= '0';
            cmd_status_req_o  <= '0';
            cmd_reset_error_o <= '0';

            if rst_i = '1' then
                state_s         <= S_WAIT_SOF;
                length_s        <= 0;
                command_s       <= (others => '0');
                payload_s       <= (others => (others => '0'));
                payload_index_s <= 0;
                crc_calc_s      <= (others => '0');
                cmd_type_o      <= (others => '0');
                seq_id_o        <= (others => '0');
                error_code_o    <= C_ERR_NONE;

            else
                -- UART-level framing error. This means the byte itself was broken.
                if rx_framing_error_i = '1' then
                    frame_valid_o   <= '0';
                    crc_ok_o        <= '0';
                    cmd_valid_o     <= '0';
                    error_code_o    <= C_ERR_COMM;
                    nack_required_o <= '1';
                    state_s         <= S_WAIT_SOF;

                elsif rx_valid_i = '1' then
                    case state_s is

                        when S_WAIT_SOF =>
                            if rx_data_i = C_SOF then
                                crc_calc_s      <= (others => '0');
                                length_s        <= 0;
                                command_s       <= (others => '0');
                                payload_index_s <= 0;
                                state_s         <= S_GET_LENGTH;
                            end if;

                        when S_GET_LENGTH =>
                            if rx_data_i = x"00" or to_integer(unsigned(rx_data_i)) > C_MAX_LENGTH then
                                -- Impossible length for our Robot Controller commands.
                                frame_valid_o   <= '0';
                                crc_ok_o        <= '0';
                                cmd_valid_o     <= '0';
                                error_code_o    <= C_ERR_INVALID_CMD;
                                nack_required_o <= '1';
                                state_s         <= S_WAIT_SOF;
                            else
                                length_s   <= to_integer(unsigned(rx_data_i));
                                crc_calc_s <= crc8_update(x"00", rx_data_i);
                                state_s    <= S_GET_COMMAND;
                            end if;

                        when S_GET_COMMAND =>
                            command_s  <= rx_data_i;
                            cmd_type_o <= rx_data_i;

                            next_crc_v := crc8_update(crc_calc_s, rx_data_i);
                            crc_calc_s <= next_crc_v;

                            -- If length = 1, command has no payload.
                            if length_s = 1 then
                                state_s <= S_GET_CRC;
                            else
                                payload_index_s <= 0;
                                state_s <= S_GET_PAYLOAD;
                            end if;

                        when S_GET_PAYLOAD =>
                            payload_s(payload_index_s) <= rx_data_i;
                            next_crc_v := crc8_update(crc_calc_s, rx_data_i);
                            crc_calc_s <= next_crc_v;

                            -- Number of payload bytes = length - 1.
                            if payload_index_s = length_s - 2 then
                                state_s <= S_GET_CRC;
                            else
                                payload_index_s <= payload_index_s + 1;
                            end if;

                        when S_GET_CRC =>
                            crc_ok_v := rx_data_i = crc_calc_s;
                            cmd_ok_v := command_and_length_valid(command_s, length_s);

                            -- The frame reached the CRC byte. Structurally it was complete.
                            frame_valid_o <= '1';
                            cmd_type_o    <= command_s;

                            if crc_ok_v then
                                crc_ok_o <= '1';
                            else
                                crc_ok_o <= '0';
                            end if;

                            if cmd_ok_v then
                                cmd_valid_o <= '1';
                            else
                                cmd_valid_o <= '0';
                            end if;

                            if not crc_ok_v then
                                error_code_o    <= C_ERR_CRC;
                                nack_required_o <= '1';

                            elsif not cmd_ok_v then
                                error_code_o    <= C_ERR_INVALID_CMD;
                                nack_required_o <= '1';

                            else
                                error_code_o <= C_ERR_NONE;

                                case command_s is
                                    when C_CMD_START =>
                                        seq_id_o       <= payload_s(0);
                                        cmd_start_o    <= '1';
                                        ack_required_o <= '1';

                                    when C_CMD_STOP =>
                                        cmd_stop_o     <= '1';
                                        ack_required_o <= '1';

                                    when C_CMD_PAUSE =>
                                        cmd_pause_o    <= '1';
                                        ack_required_o <= '1';

                                    when C_CMD_RESUME =>
                                        cmd_resume_o   <= '1';
                                        ack_required_o <= '1';

                                    when C_CMD_STATUS_REQ =>
                                        cmd_status_req_o  <= '1';
                                        status_required_o <= '1';

                                    when C_CMD_RESET_ERROR =>
                                        cmd_reset_error_o <= '1';
                                        ack_required_o    <= '1';

                                    when others =>
                                        -- Should not happen because cmd_ok_v already checked it.
                                        error_code_o    <= C_ERR_INVALID_CMD;
                                        nack_required_o <= '1';
                                end case;
                            end if;

                            state_s <= S_WAIT_SOF;

                        when others =>
                            state_s <= S_WAIT_SOF;

                    end case;
                end if;
            end if;
        end if;
    end process decoder_p;

end architecture rtl;
