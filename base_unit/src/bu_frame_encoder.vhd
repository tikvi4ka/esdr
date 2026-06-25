library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.i2c_pkg.all;

-- ============================================================================
-- BU Frame Encoder (EEPROM Instruction -> I2C Frame)
--
-- Sits between sequence_fetch/eeprom_controller and bu_i2c_tx.
-- Translates a 16-bit EEPROM instruction word into a complete I2C frame
-- ready to be transmitted to the Tool Controller.
--
-- Instruction word format (from eeprom_architecture.md):
--   [15:8] opcode  — TC command byte (matches TC command set)
--   [7:4]  param1  — first payload nibble  (4-bit, 0-15)
--   [3:0]  param2  — second payload nibble (4-bit, 0-15)
--
-- Frame format output (fed directly into bu_i2c_tx):
--   [SOF 0xAA] [LENGTH] [CMD] [PAYLOAD...] [CRC-8]
--   CRC-8: polynomial 0x07, init 0x00, computed over LENGTH+CMD+PAYLOAD
--   Matches tc_frame_decoder CRC convention exactly.
--
-- Command encoding (how 4-bit params map to TC payload bytes):
--
--   MOTOR_SET_SPEED (0x10): param1=motor_id(0-1), param2=speed(0-15)
--     Frame: [0xAA][0x03][0x10][motor_id][speed][CRC]
--
--   MOTOR_STOP (0x11):      param1=motor_id(0-1), param2=unused
--     Frame: [0xAA][0x02][0x11][motor_id][CRC]
--
--   MOTOR_STOP_ALL (0x12):  no params
--     Frame: [0xAA][0x01][0x12][CRC]
--
--   DOUT_SET (0x20):        param1=bitmask[7:4], param2=bitmask[3:0]
--     Frame: [0xAA][0x02][0x20][param1&param2][CRC]
--     Note: 8-bit bitmask reconstructed as param1(3:0) & param2(3:0)
--
--   DOUT_SET_PIN (0x21):    param1=pin(0-7), param2=value(0-1)
--     Frame: [0xAA][0x03][0x21][pin][value][CRC]
--
--   DIN_READ (0x30):        no params
--     Frame: [0xAA][0x01][0x30][CRC]
--
--   ADC_READ (0x40):        param1=channel(0-3), param2=unused
--     Frame: [0xAA][0x02][0x40][channel][CRC]
--
--   STATUS_GET (0x50):      no params
--     Frame: [0xAA][0x01][0x50][CRC]
--
--   ESTOP (0x51):           no params
--     Frame: [0xAA][0x01][0x51][CRC]
--
--   RESET (0x52):           no params
--     Frame: [0xAA][0x01][0x52][CRC]
--
-- Interface:
--   Caller presents instruction_i and pulses encode_i for 1 clock.
--   One clock later frame_data_o and frame_len_o are valid.
--   frame_ready_o pulses for 1 clock to signal the caller.
--   Caller then passes frame_data_o/frame_len_o directly to bu_i2c_tx.
--   unknown_op_o pulses if the opcode is not in the TC command set.
-- ============================================================================

entity bu_frame_encoder is
    port (
        clk_i          : in  std_logic;
        rst_n_i        : in  std_logic;

        -- Instruction from eeprom_controller (16-bit word)
        instruction_i  : in  std_logic_vector(15 downto 0);
        encode_i       : in  std_logic;   -- pulse 1 clock to encode

        -- Encoded frame output (connect directly to bu_i2c_tx)
        frame_data_o   : out frame_t;
        frame_len_o    : out integer range 0 to 8;
        frame_ready_o  : out std_logic;   -- pulses 1 clock when frame is valid

        -- Error flag
        unknown_op_o   : out std_logic    -- pulses 1 clock on unknown opcode
    );
end entity bu_frame_encoder;

architecture rtl of bu_frame_encoder is

    -- TC command opcodes (matches tc_frame_decoder constants)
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

    constant C_SOF : std_logic_vector(7 downto 0) := x"AA";

    -- CRC-8: polynomial 0x07, init 0x00
    -- Identical to tc_frame_decoder and uart_tx implementations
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

begin

    encode_p : process(clk_i)
        variable opcode_v  : std_logic_vector(7 downto 0);
        variable param1_v  : std_logic_vector(7 downto 0);
        variable param2_v  : std_logic_vector(7 downto 0);
        variable bitmask_v : std_logic_vector(7 downto 0);
        variable crc_v     : std_logic_vector(7 downto 0);
        variable frame_v   : frame_t;
        variable len_v     : integer range 0 to 8;
    begin
        if rising_edge(clk_i) then
            if rst_n_i = '0' then
                frame_data_o  <= (others => (others => '0'));
                frame_len_o   <= 0;
                frame_ready_o <= '0';
                unknown_op_o  <= '0';

            else
                frame_ready_o <= '0';
                unknown_op_o  <= '0';

                if encode_i = '1' then

                    -- Extract fields from instruction word
                    opcode_v := instruction_i(15 downto 8);
                    -- Zero-extend nibbles to full bytes for payload
                    param1_v := "0000" & instruction_i(7 downto 4);
                    param2_v := "0000" & instruction_i(3 downto 0);
                    -- Reconstruct 8-bit bitmask for DOUT_SET
                    bitmask_v := instruction_i(7 downto 4) & instruction_i(3 downto 0);

                    -- All frames start with SOF
                    frame_v(0) := C_SOF;

                    -- Build frame body based on opcode
                    -- CRC computed over LENGTH + CMD + PAYLOAD (not SOF)
                    case opcode_v is

                        -- [0xAA][0x03][0x10][motor_id][speed][CRC]
                        when C_CMD_MOTOR_SET_SPEED =>
                            crc_v      := crc8_update(x"00", x"03");
                            crc_v      := crc8_update(crc_v, C_CMD_MOTOR_SET_SPEED);
                            crc_v      := crc8_update(crc_v, param1_v);
                            crc_v      := crc8_update(crc_v, param2_v);
                            frame_v(1) := x"03";
                            frame_v(2) := C_CMD_MOTOR_SET_SPEED;
                            frame_v(3) := param1_v;   -- motor_id
                            frame_v(4) := param2_v;   -- speed
                            frame_v(5) := crc_v;
                            len_v      := 6;

                        -- [0xAA][0x02][0x11][motor_id][CRC]
                        when C_CMD_MOTOR_STOP =>
                            crc_v      := crc8_update(x"00", x"02");
                            crc_v      := crc8_update(crc_v, C_CMD_MOTOR_STOP);
                            crc_v      := crc8_update(crc_v, param1_v);
                            frame_v(1) := x"02";
                            frame_v(2) := C_CMD_MOTOR_STOP;
                            frame_v(3) := param1_v;   -- motor_id
                            frame_v(4) := crc_v;
                            len_v      := 5;

                        -- [0xAA][0x01][0x12][CRC]
                        when C_CMD_MOTOR_STOP_ALL =>
                            crc_v      := crc8_update(x"00", x"01");
                            crc_v      := crc8_update(crc_v, C_CMD_MOTOR_STOP_ALL);
                            frame_v(1) := x"01";
                            frame_v(2) := C_CMD_MOTOR_STOP_ALL;
                            frame_v(3) := crc_v;
                            len_v      := 4;

                        -- [0xAA][0x02][0x20][bitmask][CRC]
                        -- bitmask reconstructed from both nibbles: param1(3:0) & param2(3:0)
                        when C_CMD_DOUT_SET =>
                            crc_v      := crc8_update(x"00", x"02");
                            crc_v      := crc8_update(crc_v, C_CMD_DOUT_SET);
                            crc_v      := crc8_update(crc_v, bitmask_v);
                            frame_v(1) := x"02";
                            frame_v(2) := C_CMD_DOUT_SET;
                            frame_v(3) := bitmask_v;
                            frame_v(4) := crc_v;
                            len_v      := 5;

                        -- [0xAA][0x03][0x21][pin][value][CRC]
                        when C_CMD_DOUT_SET_PIN =>
                            crc_v      := crc8_update(x"00", x"03");
                            crc_v      := crc8_update(crc_v, C_CMD_DOUT_SET_PIN);
                            crc_v      := crc8_update(crc_v, param1_v);
                            crc_v      := crc8_update(crc_v, param2_v);
                            frame_v(1) := x"03";
                            frame_v(2) := C_CMD_DOUT_SET_PIN;
                            frame_v(3) := param1_v;   -- pin
                            frame_v(4) := param2_v;   -- value
                            frame_v(5) := crc_v;
                            len_v      := 6;

                        -- [0xAA][0x01][0x30][CRC]
                        when C_CMD_DIN_READ =>
                            crc_v      := crc8_update(x"00", x"01");
                            crc_v      := crc8_update(crc_v, C_CMD_DIN_READ);
                            frame_v(1) := x"01";
                            frame_v(2) := C_CMD_DIN_READ;
                            frame_v(3) := crc_v;
                            len_v      := 4;

                        -- [0xAA][0x02][0x40][channel][CRC]
                        when C_CMD_ADC_READ =>
                            crc_v      := crc8_update(x"00", x"02");
                            crc_v      := crc8_update(crc_v, C_CMD_ADC_READ);
                            crc_v      := crc8_update(crc_v, param1_v);
                            frame_v(1) := x"02";
                            frame_v(2) := C_CMD_ADC_READ;
                            frame_v(3) := param1_v;   -- channel
                            frame_v(4) := crc_v;
                            len_v      := 5;

                        -- [0xAA][0x01][0x50][CRC]
                        when C_CMD_STATUS_GET =>
                            crc_v      := crc8_update(x"00", x"01");
                            crc_v      := crc8_update(crc_v, C_CMD_STATUS_GET);
                            frame_v(1) := x"01";
                            frame_v(2) := C_CMD_STATUS_GET;
                            frame_v(3) := crc_v;
                            len_v      := 4;

                        -- [0xAA][0x01][0x51][CRC]
                        when C_CMD_ESTOP =>
                            crc_v      := crc8_update(x"00", x"01");
                            crc_v      := crc8_update(crc_v, C_CMD_ESTOP);
                            frame_v(1) := x"01";
                            frame_v(2) := C_CMD_ESTOP;
                            frame_v(3) := crc_v;
                            len_v      := 4;

                        -- [0xAA][0x01][0x52][CRC]
                        when C_CMD_RESET =>
                            crc_v      := crc8_update(x"00", x"01");
                            crc_v      := crc8_update(crc_v, C_CMD_RESET);
                            frame_v(1) := x"01";
                            frame_v(2) := C_CMD_RESET;
                            frame_v(3) := crc_v;
                            len_v      := 4;

                        when others =>
                            -- Unknown opcode — do not transmit, signal error
                            unknown_op_o <= '1';
                            len_v        := 0;

                    end case;

                    if len_v > 0 then
                        frame_data_o  <= frame_v;
                        frame_len_o   <= len_v;
                        frame_ready_o <= '1';
                    end if;

                end if;
            end if;
        end if;
    end process encode_p;

end architecture rtl;