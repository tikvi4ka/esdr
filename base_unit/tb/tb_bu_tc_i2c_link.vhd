library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;
use work.i2c_pkg.all;

-- End-to-end test of both I2C directions:
--   BU transmitter -> TC receiver
--   TC transmitter -> BU receiver
entity tb_bu_tc_i2c_link is
end entity tb_bu_tc_i2c_link;

architecture sim of tb_bu_tc_i2c_link is
    constant C_CLK_PERIOD  : time := 20 ns;
    constant C_I2C_ADDRESS : std_logic_vector(6 downto 0) := "1000010";

    signal clk_s   : std_logic := '0';
    signal rst_n_s : std_logic := '0';

    -- BU write / TC receive bus
    signal write_scl_s          : std_logic;
    signal write_sda_s          : std_logic;
    signal bu_tx_sda_drive_s    : std_logic;
    signal tc_rx_sda_drive_s    : std_logic;
    signal bu_tx_start_s        : std_logic := '0';
    signal bu_tx_busy_s         : std_logic;
    signal bu_tx_done_s         : std_logic;
    signal bu_tx_ack_error_s    : std_logic;
    signal tc_rx_data_s         : std_logic_vector(7 downto 0);
    signal tc_rx_valid_s        : std_logic;
    signal tc_rx_busy_s         : std_logic;
    signal tc_rx_error_s        : std_logic;
    signal write_frame_s        : frame_t := (others => (others => '0'));
    signal write_len_s          : integer range 0 to 8 := 0;
    signal write_received_s     : frame_t := (others => (others => '0'));
    signal write_count_s        : integer range 0 to 8 := 0;
    signal write_error_seen_s   : std_logic := '0';

    -- BU read / TC transmit bus
    signal read_scl_s           : std_logic;
    signal read_sda_s           : std_logic;
    signal bu_rx_sda_drive_s    : std_logic;
    signal tc_tx_sda_drive_s    : std_logic;
    signal bu_rx_start_s        : std_logic := '0';
    signal bu_rx_data_s         : std_logic_vector(7 downto 0);
    signal bu_rx_valid_s        : std_logic;
    signal bu_rx_busy_s         : std_logic;
    signal bu_rx_done_s         : std_logic;
    signal bu_rx_ack_error_s    : std_logic;
    signal tc_tx_busy_s         : std_logic;
    signal tc_tx_done_s         : std_logic;
    signal tc_tx_ack_error_s    : std_logic;
    signal read_frame_s         : frame_t := (others => (others => '0'));
    signal read_len_s           : integer range 0 to 8 := 0;
    signal read_received_s      : frame_t := (others => (others => '0'));
    signal read_count_s         : integer range 0 to 8 := 0;
    signal read_error_seen_s    : std_logic := '0';
    
begin
    clk_s <= not clk_s after C_CLK_PERIOD / 2;

    -- Wired-AND/open-drain SDA resolution (incl pull-up)
    write_sda_s <= '0' when bu_tx_sda_drive_s = '0' or
                            tc_rx_sda_drive_s = '0' else '1';
    read_sda_s  <= '0' when bu_rx_sda_drive_s = '0' or
                            tc_tx_sda_drive_s = '0' else '1';

    bu_tx_inst : entity work.bu_i2c_tx
        generic map (
            CLK_DIV => 4
        )
        port map (
            clk_i        => clk_s,
            rst_n_i      => rst_n_s,
            sda_i        => write_sda_s,
            sda_o        => bu_tx_sda_drive_s,
            scl_o        => write_scl_s,
            address_i    => C_I2C_ADDRESS,
            rw_i         => '0',
            frame_data_i => write_frame_s,
            frame_len_i  => write_len_s,
            start_i      => bu_tx_start_s,
            busy_o       => bu_tx_busy_s,
            done_o       => bu_tx_done_s,
            ack_error_o  => bu_tx_ack_error_s
        );

    tc_rx_inst : entity work.tc_i2c_rx
        generic map (
            I2C_ADDRESS => C_I2C_ADDRESS
        )
        port map (
            clk_i       => clk_s,
            rst_n_i     => rst_n_s,
            scl_i       => write_scl_s,
            sda_i       => write_sda_s,
            sda_drive_o => tc_rx_sda_drive_s,
            rx_data_o   => tc_rx_data_s,
            rx_valid_o  => tc_rx_valid_s,
            busy_o      => tc_rx_busy_s,
            error_o     => tc_rx_error_s
        );

    bu_rx_inst : entity work.bu_i2c_rx
        generic map (
            CLK_DIV   => 4,
            MAX_BYTES => 8
        )
        port map (
            clk_i       => clk_s,
            rst_n_i     => rst_n_s,
            sda_i       => read_sda_s,
            sda_o       => bu_rx_sda_drive_s,
            scl_o       => read_scl_s,
            address_i   => C_I2C_ADDRESS,
            read_len_i  => read_len_s,
            start_i     => bu_rx_start_s,
            rx_data_o   => bu_rx_data_s,
            rx_valid_o  => bu_rx_valid_s,
            busy_o      => bu_rx_busy_s,
            done_o      => bu_rx_done_s,
            ack_error_o => bu_rx_ack_error_s
        );

    tc_tx_inst : entity work.tc_i2c_tx
        generic map (
            I2C_ADDRESS => C_I2C_ADDRESS
        )
        port map (
            clk_i        => clk_s,
            rst_n_i      => rst_n_s,
            scl_i        => read_scl_s,
            sda_i        => read_sda_s,
            sda_drive_o  => tc_tx_sda_drive_s,
            frame_data_i => read_frame_s,
            frame_len_i  => read_len_s,
            busy_o       => tc_tx_busy_s,
            done_o       => tc_tx_done_s,
            ack_error_o  => tc_tx_ack_error_s
        );

    monitor_p : process(clk_s)
    begin
        if rising_edge(clk_s) then
            if rst_n_s = '0' then
                write_count_s      <= 0;
                read_count_s       <= 0;
                write_error_seen_s <= '0';
                read_error_seen_s  <= '0';
            else
                if tc_rx_valid_s = '1' then
                    write_received_s(write_count_s) <= tc_rx_data_s;
                    write_count_s <= write_count_s + 1;
                end if;

                if bu_rx_valid_s = '1' then
                    read_received_s(read_count_s) <= bu_rx_data_s;
                    read_count_s <= read_count_s + 1;
                end if;

                if bu_tx_ack_error_s = '1' or tc_rx_error_s = '1' then
                    write_error_seen_s <= '1';
                end if;

                if bu_rx_ack_error_s = '1' or tc_tx_ack_error_s = '1' then
                    read_error_seen_s <= '1';
                end if;
            end if;
        end if;
    end process monitor_p;

    stimulus_p : process
    begin
        wait for 5 * C_CLK_PERIOD;
        rst_n_s <= '1';
        wait for 3 * C_CLK_PERIOD;

        -- BU writes a complete protocol frame to the TC.
        write_frame_s(0) <= x"AA";
        write_frame_s(1) <= x"01";
        write_frame_s(2) <= x"50";
        write_frame_s(3) <= x"B7";
        write_len_s      <= 4;
        wait until rising_edge(clk_s);
        bu_tx_start_s <= '1';
        wait until rising_edge(clk_s);
        bu_tx_start_s <= '0';

        wait until bu_tx_done_s = '1' for 50 us;
        assert bu_tx_done_s = '1'
            report "BU->TC transaction timed out" severity failure;
        wait until rising_edge(clk_s);

        assert write_error_seen_s = '0'
            report "BU->TC transaction reported an address/ACK error"
            severity failure;
        assert write_count_s = 4
            report "TC received the wrong number of bytes" severity failure;
        assert write_received_s(0) = x"AA" and
               write_received_s(1) = x"01" and
               write_received_s(2) = x"50" and
               write_received_s(3) = x"B7"
            report "TC received incorrect byte data or byte order"
            severity failure;

        -- TC returns a two-byte response to a BU read request.
        read_frame_s(0) <= x"81";
        read_frame_s(1) <= x"5A";
        read_len_s      <= 2;
        wait until rising_edge(clk_s);
        bu_rx_start_s <= '1';
        wait until rising_edge(clk_s);
        bu_rx_start_s <= '0';

        wait until bu_rx_done_s = '1' for 50 us;
        assert bu_rx_done_s = '1'
            report "TC->BU transaction timed out" severity failure;
        wait until rising_edge(clk_s);

        assert read_error_seen_s = '0'
            report "TC->BU transaction reported an address/ACK error"
            severity failure;
        assert read_count_s = 2
            report "BU received the wrong number of bytes" severity failure;
        assert read_received_s(0) = x"81" and
               read_received_s(1) = x"5A"
            report "BU received incorrect byte data or byte order"
            severity failure;

        report "PASS: BU <-> TC I2C link works in both directions";
        stop;
        wait;
    end process stimulus_p;
end architecture sim;
