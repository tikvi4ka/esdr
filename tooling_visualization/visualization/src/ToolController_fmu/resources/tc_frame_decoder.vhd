library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- TC Frame Decoder
--
-- Consumes the byte stream from tc_i2c_rx and decodes Base Unit command
-- frames into structured signals for cmd_executor
--
-- Frame format (see Internal Specifications Document):
--   [SOF 0xAA] [LENGTH] [CMD] [PAYLOAD...] [CRC-8]
--
--   LENGTH = number of bytes from CMD to end of payload (not including CRC).
--   CRC-8  = polynomial 0x07, init 0x00, computed over LENGTH+CMD+PAYLOAD.
--
-- Supported TC commands (see Internal Specifications Document):
--   0x10  MOTOR_SET_SPEED   payload: [motor_id][speed]   length = 0x03
--   0x11  MOTOR_STOP        payload: [motor_id]           length = 0x02
--   0x12  MOTOR_STOP_ALL    no payload                    length = 0x01
--   0x20  DOUT_SET          payload: [bitmask]            length = 0x02
--   0x21  DOUT_SET_PIN      payload: [pin][value]         length = 0x03
--   0x30  DIN_READ          no payload                    length = 0x01
--   0x40  ADC_READ          payload: [channel]            length = 0x02
--   0x50  STATUS_GET        no payload                    length = 0x01
--   0x51  ESTOP             no payload                    length = 0x01
--   0x52  RESET             no payload                    length = 0x01

-- TODO: take byte stream from i2c rx and decode into frames, send to command exec

entity tc_frame_decoder is
    port (
        clk_i   : in  std_logic;
        rst_i   : in  std_logic;

        -- byte stream from tc_i2c_rx
        rx_data_i  : in  std_logic_vector(7 downto 0);
        rx_valid_i : in  std_logic;
        rx_error_i : in  std_logic;   -- I2C address error from tc_i2c_rx

        -- Frame-level status (one-shots)
        frame_valid_o : out std_logic;   -- frame reached CRC byte
        crc_ok_o      : out std_logic;   -- CRC matched
        cmd_valid_o   : out std_logic;   -- cmd known + CRC ok, safe to execute

        -- decoded command fields
        cmd_o      : out std_logic_vector(7 downto 0);
        payload1_o : out std_logic_vector(7 downto 0);
        payload2_o : out std_logic_vector(7 downto 0);

        error_code_o : out std_logic_vector(7 downto 0);

        -- Response triggers for response_encoder (one-shots)
        ack_required_o  : out std_logic;
        nack_required_o : out std_logic;
        data_required_o : out std_logic;   -- DIN_READ or ADC_READ response needed

        -- command pulses for cmd_executor (one-shots, only on the valid frame)
        cmd_motor_set_speed_o : out std_logic;
        cmd_motor_stop_o      : out std_logic;
        cmd_motor_stop_all_o  : out std_logic;
        cmd_dout_set_o        : out std_logic;
        cmd_dout_set_pin_o    : out std_logic;
        cmd_din_read_o        : out std_logic;
        cmd_adc_read_o        : out std_logic;
        cmd_status_get_o      : out std_logic;
        cmd_estop_o           : out std_logic;
        cmd_reset_o           : out std_logic
    );
end entity tc_frame_decoder;

architecture rtl of tc_frame_decoder is

    -- Frame constants
    constant C_SOF        : std_logic_vector(7 downto 0) := x"AA";
    constant C_MAX_LENGTH : integer := 3;   -- CMD + up to 2 payload bytes

    -- TC command opcodes (see Internal Specifications Document, Table: TC Instruction Set)
    constant C_CMD_MOTOR_SET_SPEED : std_logic_vector(7 downto 0) := x"10";
    constant C_CMD_MOTOR_STOP      : std_logic_vector(7 downto 0) := x"11";
    constant C_CMD_MOTOR_STOP_ALL  : std_logic_vector(7 downto 0) := x"12";
    constant C_CMD_DOUT_SET        : std_logic_vector(7 downto 0) := x"20";
    constant C_CMD_DOUT_SET_PIN    : std_logic_vector(7 downto 0) := x"21";
    constant C_CMD_DIN_READ        : std_logic_vector(7 downto 0) := x"30";
    constant C_CMD_ADC_READ        : std_logic_vector(7 downto 0) := x"40";
    constant C_CMD_STATUS_GET      : std_logic_vector(7 downto 0) := x"50";
    constant C_CMD_ESTOP           : std_logic_vector(7 downto 0) := x"51";
    constant C_CMD_RESET           : std_logic_vector(7 downto 0) := x"52";

    -- error codes (see Internal Specifications Document, Table: TC Error Codes)
    constant C_ERR_NONE        : std_logic_vector(7 downto 0) := x"00";
    constant C_ERR_INVALID_CMD : std_logic_vector(7 downto 0) := x"01";
    constant C_ERR_COMM        : std_logic_vector(7 downto 0) := x"04";
    constant C_ERR_CRC         : std_logic_vector(7 downto 0) := x"06";

    -- FSM states, see bu_input_decoder
    type state_t is (
        S_WAIT_SOF,
        S_GET_LENGTH,
        S_GET_CMD,
        S_GET_PAYLOAD,
        S_GET_CRC
    );

    signal state_s         : state_t := S_WAIT_SOF;
    signal length_s        : integer range 0 to C_MAX_LENGTH := 0;
    signal cmd_s           : std_logic_vector(7 downto 0) := (others => '0');
    signal payload1_s      : std_logic_vector(7 downto 0) := (others => '0');
    signal payload2_s      : std_logic_vector(7 downto 0) := (others => '0');
    signal payload_index_s : integer range 0 to 2 := 0;
    signal crc_calc_s      : std_logic_vector(7 downto 0) := (others => '0');

    -- CRC-8: polynomial x^8+x^2+x+1 = 0x07, init 0x00
    -- see bu_input_decoder and uart_tx implementations
    function crc8_update (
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

    function cmd_and_length_valid (
        cmd_v    : std_logic_vector(7 downto 0);
        length_v : integer
    ) return boolean is
    begin
        case cmd_v is
            when C_CMD_MOTOR_SET_SPEED => return length_v = 3;
            when C_CMD_MOTOR_STOP      => return length_v = 2;
            when C_CMD_DOUT_SET        => return length_v = 2;
            when C_CMD_DOUT_SET_PIN    => return length_v = 3;
            when C_CMD_ADC_READ        => return length_v = 2;
            when C_CMD_MOTOR_STOP_ALL
               | C_CMD_DIN_READ
               | C_CMD_STATUS_GET
               | C_CMD_ESTOP
               | C_CMD_RESET           => return length_v = 1;
            when others                => return false;
        end case;
    end function;

begin

    decoder_p : process(clk_i)
        variable next_crc_v : std_logic_vector(7 downto 0);
        variable crc_ok_v   : boolean;
        variable cmd_ok_v   : boolean;
    begin
        if rising_edge(clk_i) then
            -- default: all pulse outputs low
            frame_valid_o         <= '0';
            crc_ok_o              <= '0';
            cmd_valid_o           <= '0';
            ack_required_o        <= '0';
            nack_required_o       <= '0';
            data_required_o       <= '0';
            cmd_motor_set_speed_o <= '0';
            cmd_motor_stop_o      <= '0';
            cmd_motor_stop_all_o  <= '0';
            cmd_dout_set_o        <= '0';
            cmd_dout_set_pin_o    <= '0';
            cmd_din_read_o        <= '0';
            cmd_adc_read_o        <= '0';
            cmd_status_get_o      <= '0';
            cmd_estop_o           <= '0';
            cmd_reset_o           <= '0';

            if rst_i = '1' then
                state_s         <= S_WAIT_SOF;
                length_s        <= 0;
                cmd_s           <= (others => '0');
                payload1_s      <= (others => '0');
                payload2_s      <= (others => '0');
                payload_index_s <= 0;
                crc_calc_s      <= (others => '0');
                cmd_o           <= (others => '0');
                payload1_o      <= (others => '0');
                payload2_o      <= (others => '0');
                error_code_o    <= C_ERR_NONE;

            else
                -- I2C-level error (address mismatch from tc_i2c_rx)
                -- treat as a communication error and reset the frame FSM.
                if rx_error_i = '1' then
                    error_code_o    <= C_ERR_COMM;
                    nack_required_o <= '1';
                    state_s         <= S_WAIT_SOF;

                elsif rx_valid_i = '1' then
                    case state_s is

                        -- Wait for start-of-frame byte 0xAA
                        when S_WAIT_SOF =>
                            if rx_data_i = C_SOF then
                                crc_calc_s      <= (others => '0');
                                length_s        <= 0;
                                cmd_s           <= (others => '0');
                                payload1_s      <= (others => '0');
                                payload2_s      <= (others => '0');
                                payload_index_s <= 0;
                                state_s         <= S_GET_LENGTH;
                            end if;
                            -- non-SOF bytes before a frame are discarded

                        -- LENGTH byte: number of bytes from CMD to end of payload
                        when S_GET_LENGTH =>
                            if rx_data_i = x"00" or
                               to_integer(unsigned(rx_data_i)) > C_MAX_LENGTH then
                                -- length wrong for any TC command
                                error_code_o    <= C_ERR_INVALID_CMD;
                                nack_required_o <= '1';
                                state_s         <= S_WAIT_SOF;
                            else
                                length_s   <= to_integer(unsigned(rx_data_i));
                                crc_calc_s <= crc8_update(x"00", rx_data_i);
                                state_s    <= S_GET_CMD;
                            end if;

                        -- CMD byte
                        when S_GET_CMD =>
                            cmd_s      <= rx_data_i;
                            next_crc_v := crc8_update(crc_calc_s, rx_data_i);
                            crc_calc_s <= next_crc_v;

                            -- length=1 means CMD only, no payload bytes
                            if length_s = 1 then
                                state_s <= S_GET_CRC;
                            else
                                payload_index_s <= 0;
                                state_s         <= S_GET_PAYLOAD;
                            end if;

                        -- PAYLOAD bytes (0, 1, or 2 bytes depending on length)
                        -- payload_index_s counts how many we have received
                        when S_GET_PAYLOAD =>
                            next_crc_v := crc8_update(crc_calc_s, rx_data_i);
                            crc_calc_s <= next_crc_v;

                            if payload_index_s = 0 then
                                payload1_s <= rx_data_i;
                            else
                                payload2_s <= rx_data_i;
                            end if;

                            -- length - 1 = total payload bytes expected
                            if payload_index_s = length_s - 2 then
                                state_s <= S_GET_CRC;
                            else
                                payload_index_s <= payload_index_s + 1;
                            end if;

                        -- CRC byte
                        when S_GET_CRC =>
                            crc_ok_v := rx_data_i = crc_calc_s;
                            cmd_ok_v := cmd_and_length_valid(cmd_s, length_s);

                            frame_valid_o <= '1';

                            if crc_ok_v then
                                crc_ok_o <= '1';
                            end if;

                            if crc_ok_v and cmd_ok_v then
                                cmd_valid_o <= '1';
                            end if;

                            if not crc_ok_v then
                                error_code_o    <= C_ERR_CRC;
                                nack_required_o <= '1';

                            elsif not cmd_ok_v then
                                error_code_o    <= C_ERR_INVALID_CMD;
                                nack_required_o <= '1';

                            else
                                -- valid frame
                                error_code_o <= C_ERR_NONE;
                                cmd_o        <= cmd_s;
                                payload1_o   <= payload1_s;
                                payload2_o   <= payload2_s;

                                case cmd_s is
                                    when C_CMD_MOTOR_SET_SPEED =>
                                        cmd_motor_set_speed_o <= '1';
                                        ack_required_o        <= '1';

                                    when C_CMD_MOTOR_STOP =>
                                        cmd_motor_stop_o <= '1';
                                        ack_required_o   <= '1';

                                    when C_CMD_MOTOR_STOP_ALL =>
                                        cmd_motor_stop_all_o <= '1';
                                        ack_required_o       <= '1';

                                    when C_CMD_DOUT_SET =>
                                        cmd_dout_set_o <= '1';
                                        ack_required_o <= '1';

                                    when C_CMD_DOUT_SET_PIN =>
                                        cmd_dout_set_pin_o <= '1';
                                        ack_required_o     <= '1';

                                    when C_CMD_DIN_READ =>
                                        cmd_din_read_o  <= '1';
                                        data_required_o <= '1';

                                    when C_CMD_ADC_READ =>
                                        cmd_adc_read_o  <= '1';
                                        data_required_o <= '1';

                                    when C_CMD_STATUS_GET =>
                                        cmd_status_get_o <= '1';
                                        data_required_o  <= '1';

                                    when C_CMD_ESTOP =>
                                        cmd_estop_o    <= '1';
                                        ack_required_o <= '1';

                                    when C_CMD_RESET =>
                                        cmd_reset_o    <= '1';
                                        ack_required_o <= '1';

                                    when others =>
                                        -- cmd_and_length_valid already covers this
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
