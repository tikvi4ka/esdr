library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- ============================================================================
-- TC Response Encoder
--
-- Builds and transmits response frames back to the Base Unit over I2C.
-- Triggered by 1-clock pulses from tc_cmd_executor.
--
-- Response frame format (same as incoming frame):
--   [SOF 0xAA] [LENGTH] [TYPE] [PAYLOAD...] [CRC-8]
--
-- Response types:
--   ACK    0x81 : length=1, no payload
--   NACK   0x82 : length=2, payload=error_code
--   DATA   0x83 : length=2 or more, payload=data bytes
--
-- CRC-8: polynomial 0x07, init 0x00, computed over LENGTH+TYPE+PAYLOAD.
-- Same CRC function as tc_frame_decoder and bu_input_decoder.
--
-- I2C TX: this entity drives scl_o and sda_drive_o (open-drain).
-- tc_top implements: sda_io <= '0' when sda_drive_o='0' else 'Z'
-- SCL is generated internally from clk_i using SCL_DIV generic.
-- ============================================================================

entity tc_response_encoder is
    generic (
        SCL_DIV : positive := 250   -- SCL half-period in clk cycles
                                    -- e.g. 50MHz clk / 250 = 100kHz I2C
    );
    port (
        clk_i      : in  std_logic;
        rst_n_i    : in  std_logic;

        -- Trigger pulses from tc_cmd_executor (1-clock each)
        ack_i      : in  std_logic;
        nack_i     : in  std_logic;
        data_i     : in  std_logic;

        -- Data to include in response (stable when trigger fires)
        error_code_i  : in  std_logic_vector(7 downto 0);
        data_byte_i   : in  std_logic_vector(7 downto 0);   -- for DATA response

        -- I2C TX bus (open-drain — tc_top drives sda_io)
        scl_o         : out std_logic;
        sda_drive_o   : out std_logic;   -- '0' = pull SDA low

        busy_o        : out std_logic
    );
end entity tc_response_encoder;

architecture rtl of tc_response_encoder is
begin
    -- TODO: implement response encoder
    -- Hints:
    -- 1. On trigger: build frame array based on ack/nack/data type
    --    ACK:  [0xAA][0x01][0x81][CRC]
    --    NACK: [0xAA][0x02][0x82][error_code][CRC]
    --    DATA: [0xAA][0x02][0x83][data_byte][CRC]
    -- 2. Use a frame FSM (same pattern as uart_tx.vhd F_IDLE->F_LOAD->F_SEND)
    -- 3. Use a bit FSM to serialize each byte over I2C:
    --    START -> ADDR(0x42 write=0x84) -> ACK_READ -> DATA_BYTES -> STOP
    -- 4. Generate SCL using a counter that counts to SCL_DIV
    -- 5. CRC computed incrementally as frame is built (same crc8 function)
    -- 6. busy_o high while transmitting
end architecture rtl;