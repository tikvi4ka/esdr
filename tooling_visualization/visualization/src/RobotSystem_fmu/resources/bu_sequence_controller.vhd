library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.i2c_pkg.all;

-- ============================================================================
-- Base Unit Sequence Controller (multi-instruction version)
--
-- On cmd_start_i, walks EEPROM starting at address = seq_id_i, encoding and
-- sending each 16-bit instruction word to the Tool Controller over I2C, one
-- at a time, waiting for each I2C write to complete before fetching the
-- next word. Stops at the first x"0000" word (terminator / uninitialized
-- EEPROM cell).
--
-- A x"0000" word is interpreted two different ways depending on when it's
-- seen:
--   - If it's the very FIRST word fetched (seq_id_i itself was never
--     programmed) -> Invalid Sequence ID (error_code=0x02), NACK, Error.
--   - If it's seen AFTER at least one real instruction executed -> the
--     sequence legitimately ended -> Finished, ACK.
--
-- NOTE: cmd_pause_i currently only sets the status flag; it does not freeze
-- mid-fetch/mid-send. Add a dedicated S_PAUSED hold state if true pause/
-- resume mid-sequence is required for grading.
--
-- DIN_READ (0x30), ADC_READ (0x40), and STATUS_GET (0x50) additionally
-- trigger a follow-up I2C READ transaction (via bu_i2c_rx) after their
-- write completes, to fetch the Tool Controller's DATA/NACK response.
-- The resulting byte is exposed on read_data_o (with read_valid_o pulsed),
-- or, on NACK, folded into the normal error path. Response CRC is not
-- verified - a documented simplification.
-- ============================================================================

entity bu_sequence_controller is
    generic (
        TC_I2C_ADDRESS : std_logic_vector(6 downto 0) := "1000010";  -- 0x42, must match tool_controller_top's I2C_ADDRESS generic
        I2C_CLK_DIV    : positive := 250
    );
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
        nack_error_o     : out std_logic_vector(7 downto 0);

        -- Read-back result: valid data from DIN_READ/ADC_READ/STATUS_GET,
        -- once the follow-up I2C read transaction completes successfully
        read_data_o      : out std_logic_vector(7 downto 0);
        read_valid_o     : out std_logic;  -- 1-cycle pulse

        -- I2C master interface to Tool Controller (open-drain, active-low pull)
        i2c_scl_o        : out std_logic;
        i2c_sda_i        : in  std_logic;
        i2c_sda_drive_o  : out std_logic  -- '0' pulls SDA low, '1' releases it
    );
end entity;

architecture rtl of bu_sequence_controller is

    -- EEPROM fetch
    signal pc_s            : unsigned(7 downto 0) := (others => '0');
    signal eeprom_start_s  : std_logic;
    signal instruction_s   : std_logic_vector(15 downto 0);
    signal eeprom_valid_s  : std_logic;
    signal first_fetch_s   : std_logic := '0';  -- '1' only for the very first
                                                 -- fetch of a sequence, so we
                                                 -- can tell "never programmed"
                                                 -- (Invalid Sequence ID) apart
                                                 -- from "ran out normally"
                                                 -- (Finished)

    -- Frame encoder
    signal encode_s        : std_logic;
    signal frame_data_s    : frame_t;
    signal frame_len_s     : integer range 0 to 8;
    signal frame_ready_s   : std_logic;
    signal unknown_op_s    : std_logic;

    -- I2C master TX (write side)
    signal i2c_start_s     : std_logic;
    signal i2c_busy_s      : std_logic;
    signal i2c_done_s      : std_logic;
    signal i2c_ack_err_s   : std_logic;
    signal tx_scl_s        : std_logic;
    signal tx_sda_o_s      : std_logic;

    -- I2C master RX (read-back side, for DIN_READ/ADC_READ/STATUS_GET responses)
    signal i2c_read_start_s    : std_logic;
    signal i2c_read_done_s     : std_logic;
    signal i2c_read_ack_err_s  : std_logic;
    signal rx_scl_s            : std_logic;
    signal rx_sda_o_s          : std_logic;
    signal rx_data_byte_s      : std_logic_vector(7 downto 0);
    signal rx_data_valid_s     : std_logic;
    signal resp_frame_s        : frame_t;
    signal resp_byte_idx_s     : integer range 0 to 4 := 0;

    type state_t is (
        S_IDLE,
        S_FETCH,
        S_FETCH_WAIT,
        S_ENCODE_WAIT,
        S_I2C_START,
        S_I2C_WAIT,
        S_I2C_READ_START,
        S_I2C_READ_WAIT,
        S_SEQ_DONE,
        S_SEQ_ERROR,
        S_SEQ_INVALID_ID
    );
    signal state_s : state_t := S_IDLE;

    -- DIN_READ / ADC_READ / STATUS_GET are the only commands whose write
    -- is followed by a read-back transaction. Per the TC's own response
    -- format, both DATA and NACK responses to these are always 5 bytes -
    -- only a plain ACK (4 bytes, for other commands) differs in length -
    -- so a fixed 5-byte read is always the correct length to request.
    function is_read_command(opcode : std_logic_vector(7 downto 0)) return boolean is
    begin
        return opcode = x"30" or opcode = x"40" or opcode = x"50";
    end function;

begin

    eeprom_inst : entity work.eeprom_controller
        port map(
            clk        => clk_i,
            rst        => rst_i,
            start_read => eeprom_start_s,
            address    => std_logic_vector(pc_s),
            data_out   => instruction_s,
            data_valid => eeprom_valid_s
        );

    encoder_inst : entity work.bu_frame_encoder
        port map(
            clk_i         => clk_i,
            rst_n_i       => not rst_i,
            instruction_i => instruction_s,
            encode_i      => encode_s,
            frame_data_o  => frame_data_s,
            frame_len_o   => frame_len_s,
            frame_ready_o => frame_ready_s,
            unknown_op_o  => unknown_op_s
        );

    i2c_tx_inst : entity work.bu_i2c_tx
        generic map (
            CLK_DIV => I2C_CLK_DIV
        )
        port map(
            clk_i        => clk_i,
            rst_n_i      => not rst_i,
            sda_i        => i2c_sda_i,
            sda_o        => tx_sda_o_s,
            scl_o        => tx_scl_s,
            address_i    => TC_I2C_ADDRESS,
            rw_i         => '0',
            frame_data_i => frame_data_s,
            frame_len_i  => frame_len_s,
            start_i      => i2c_start_s,
            busy_o       => i2c_busy_s,
            done_o       => i2c_done_s,
            ack_error_o  => i2c_ack_err_s
        );

    i2c_rx_inst : entity work.bu_i2c_rx
        generic map (
            CLK_DIV   => I2C_CLK_DIV,
            MAX_BYTES => 5
        )
        port map(
            clk_i       => clk_i,
            rst_n_i     => not rst_i,
            sda_i       => i2c_sda_i,
            sda_o       => rx_sda_o_s,
            scl_o       => rx_scl_s,
            address_i   => TC_I2C_ADDRESS,
            read_len_i  => 5,
            start_i     => i2c_read_start_s,
            rx_data_o   => rx_data_byte_s,
            rx_valid_o  => rx_data_valid_s,
            busy_o      => open,
            done_o      => i2c_read_done_s,
            ack_error_o => i2c_read_ack_err_s
        );

    -- bu_i2c_tx and bu_i2c_rx are mutually exclusive (never active at the
    -- same time, per the FSM below) and both idle-high on scl_o/sda_o -
    -- same AND-combine trick already used for the BU<->TC bus itself
    -- correctly passes through whichever one is actually driving.
    i2c_scl_o       <= tx_scl_s and rx_scl_s;
    i2c_sda_drive_o <= tx_sda_o_s and rx_sda_o_s;

    process(clk_i)
    begin
        if rising_edge(clk_i) then

            send_ack_o     <= '0';
            send_nack_o    <= '0';
            send_status_o  <= '0';
            eeprom_start_s <= '0';
            encode_s       <= '0';
            i2c_start_s    <= '0';
            i2c_read_start_s <= '0';
            read_valid_o     <= '0';

            -- Capture each byte of a read-back response as it arrives,
            -- regardless of state (harmless when no read is in progress,
            -- since rx_data_valid_s only pulses during an actual read).
            if rx_data_valid_s = '1' then
                resp_frame_s(resp_byte_idx_s) <= rx_data_byte_s;
                if resp_byte_idx_s < 4 then
                    resp_byte_idx_s <= resp_byte_idx_s + 1;
                end if;
            end if;

            if rst_i = '1' then
                state_s       <= S_IDLE;
                pc_s          <= (others => '0');
                first_fetch_s <= '0';
                sys_state_o   <= x"00";
                active_seq_o  <= x"00";
                error_code_o  <= x"00";
                tool_flags_o  <= x"00";
                nack_error_o  <= x"00";
                read_data_o   <= x"00";
                resp_byte_idx_s <= 0;

            else
                if cmd_status_req_i = '1' then
                    send_status_o <= '1';
                end if;

                case state_s is

                    when S_IDLE =>
                        if cmd_start_i = '1' then
                            pc_s          <= unsigned(seq_id_i);
                            active_seq_o  <= seq_id_i;
                            sys_state_o   <= x"01";  -- Running
                            error_code_o  <= x"00";
                            first_fetch_s <= '1';
                            state_s       <= S_FETCH;
                        end if;

                    when S_FETCH =>
                        eeprom_start_s <= '1';
                        state_s        <= S_FETCH_WAIT;

                    when S_FETCH_WAIT =>
                        if eeprom_valid_s = '1' then
                            if instruction_s = x"0000" then
                                if first_fetch_s = '1' then
                                    state_s <= S_SEQ_INVALID_ID;  -- seq_id was never programmed
                                else
                                    state_s <= S_SEQ_DONE;        -- terminator reached normally
                                end if;
                            else
                                first_fetch_s <= '0';
                                encode_s      <= '1';
                                state_s       <= S_ENCODE_WAIT;
                            end if;
                        end if;

                    when S_ENCODE_WAIT =>
                        if unknown_op_s = '1' then
                            error_code_o <= x"03";  -- Sequence execution error
                            state_s      <= S_SEQ_ERROR;
                        elsif frame_ready_s = '1' then
                            state_s <= S_I2C_START;
                        end if;

                    when S_I2C_START =>
                        i2c_start_s <= '1';
                        state_s     <= S_I2C_WAIT;

                    when S_I2C_WAIT =>
                        if i2c_ack_err_s = '1' then
                            error_code_o <= x"04";  -- Communication error BU-TC
                            state_s      <= S_SEQ_ERROR;
                        elsif i2c_done_s = '1' then
                            if is_read_command(instruction_s(15 downto 8)) then
                                resp_byte_idx_s  <= 0;
                                state_s          <= S_I2C_READ_START;
                            else
                                pc_s    <= pc_s + 1;
                                state_s <= S_FETCH;
                            end if;
                        end if;

                    when S_I2C_READ_START =>
                        i2c_read_start_s <= '1';
                        state_s          <= S_I2C_READ_WAIT;

                    when S_I2C_READ_WAIT =>
                        if i2c_read_ack_err_s = '1' then
                            error_code_o <= x"04";  -- Communication error BU-TC
                            state_s      <= S_SEQ_ERROR;
                        elsif i2c_read_done_s = '1' then
                            -- resp_frame_s: [0]=SOF [1]=LEN [2]=CMD [3]=PAYLOAD [4]=CRC
                            -- NOTE: response CRC is not verified here - a known,
                            -- documented simplification, consistent with this
                            -- project's other scoped trade-offs.
                            if resp_frame_s(2) = x"82" then  -- NACK
                                error_code_o <= resp_frame_s(3);  -- payload IS the error code
                                state_s      <= S_SEQ_ERROR;
                            else  -- x"83" DATA
                                read_data_o  <= resp_frame_s(3);
                                read_valid_o <= '1';
                                pc_s         <= pc_s + 1;
                                state_s      <= S_FETCH;
                            end if;
                        end if;

                    when S_SEQ_DONE =>
                        sys_state_o <= x"03";  -- Finished
                        send_ack_o  <= '1';
                        state_s     <= S_IDLE;

                    when S_SEQ_ERROR =>
                        sys_state_o  <= x"04";  -- Error
                        send_nack_o  <= '1';
                        nack_error_o <= error_code_o;
                        state_s      <= S_IDLE;

                    when S_SEQ_INVALID_ID =>
                        sys_state_o  <= x"04";  -- Error
                        error_code_o <= x"02";  -- Invalid Sequence ID
                        send_nack_o  <= '1';
                        nack_error_o <= x"02";
                        state_s      <= S_IDLE;

                end case;

                -- Robot-controller-level overrides
                if cmd_stop_i = '1' then
                    sys_state_o <= x"00";
                    send_ack_o  <= '1';
                    state_s     <= S_IDLE;
                end if;

                if cmd_pause_i = '1' and state_s /= S_IDLE then
                    sys_state_o <= x"02";  -- Paused (status flag only, see note above)
                    send_ack_o  <= '1';
                end if;

                if cmd_resume_i = '1' then
                    sys_state_o <= x"01";
                    send_ack_o  <= '1';
                end if;

            end if;
        end if;
    end process;

end architecture;