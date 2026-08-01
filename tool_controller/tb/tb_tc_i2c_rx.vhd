library ieee;
use ieee.std_logic_1164.all;
use std.env.all;

entity tb_tc_i2c_rx is
end entity;

architecture testbench of tb_tc_i2c_rx is
    constant CLK_PERIOD   : time := 20 ns;
    constant I2C_HALF     : time := 200 ns;
    constant I2C_ADDRESS  : std_logic_vector(6 downto 0) := "1000010";
    constant PARTIAL_BYTE : std_logic_vector(7 downto 0) := x"A0";

    type byte_array_t is array (0 to 7) of std_logic_vector(7 downto 0);

    signal clk_i              : std_logic := '0';
    signal rst_n_i            : std_logic := '0';
    signal scl_i              : std_logic := '1';
    signal master_sda_drive_s : std_logic := '1';
    signal sda_s              : std_logic;
    signal sda_drive_o        : std_logic;
    signal rx_data_o          : std_logic_vector(7 downto 0);
    signal rx_valid_o         : std_logic;
    signal busy_o             : std_logic;
    signal error_o            : std_logic;

    signal received_s       : byte_array_t := (others => (others => '0'));
    signal received_count_s : integer range 0 to 8 := 0;
    signal error_seen_s     : std_logic := '0';

    procedure i2c_start (
        signal scl       : out std_logic;
        signal sda_drive : out std_logic
    ) is
    begin
        sda_drive <= '1';
        scl <= '1';
        wait for I2C_HALF;

        sda_drive <= '0';
        wait for I2C_HALF;

        scl <= '0';
        wait for I2C_HALF;
    end procedure;

    procedure i2c_stop (
        signal scl       : out std_logic;
        signal sda_drive : out std_logic
    ) is
    begin
        scl <= '0';
        sda_drive <= '0';
        wait for I2C_HALF;

        scl <= '1';
        wait for I2C_HALF;

        sda_drive <= '1';
        wait for I2C_HALF;
    end procedure;

    procedure i2c_send_bit (
        signal scl       : out std_logic;
        signal sda_drive : out std_logic;
        constant bit_v   : in std_logic
    ) is
    begin
        scl <= '0';
        sda_drive <= bit_v;
        wait for I2C_HALF;

        scl <= '1';
        wait for I2C_HALF;

        scl <= '0';
        wait for I2C_HALF;
    end procedure;

    procedure i2c_read_ack (
        signal scl       : out std_logic;
        signal sda_drive : out std_logic;
        signal sda_bus   : in std_logic;
        variable ack_v   : out boolean
    ) is
    begin
        scl <= '0';
        sda_drive <= '1';
        wait for I2C_HALF;

        scl <= '1';
        wait for I2C_HALF / 2;

        ack_v := sda_bus = '0';

        wait for I2C_HALF / 2;
        scl <= '0';
        wait for I2C_HALF;
    end procedure;

    procedure i2c_send_byte (
        signal scl       : out std_logic;
        signal sda_drive : out std_logic;
        signal sda_bus   : in std_logic;
        constant data_v  : in std_logic_vector(7 downto 0);
        variable ack_v   : out boolean
    ) is
    begin
        for i in 7 downto 0 loop
            i2c_send_bit(scl, sda_drive, data_v(i));
        end loop;

        i2c_read_ack(scl, sda_drive, sda_bus, ack_v);
    end procedure;

begin
    clk_i <= not clk_i after CLK_PERIOD / 2;

    sda_s <= '0' when master_sda_drive_s = '0' or
                     sda_drive_o = '0'
             else '1';

    dut : entity work.tc_i2c_rx
        generic map (
            I2C_ADDRESS => I2C_ADDRESS
        )
        port map (
            clk_i       => clk_i,
            rst_n_i     => rst_n_i,
            scl_i       => scl_i,
            sda_i       => sda_s,
            sda_drive_o => sda_drive_o,
            rx_data_o   => rx_data_o,
            rx_valid_o  => rx_valid_o,
            busy_o      => busy_o,
            error_o     => error_o
        );

    monitor_p : process(clk_i)
    begin
        if rising_edge(clk_i) then
            if rst_n_i = '0' then
                received_s       <= (others => (others => '0'));
                received_count_s <= 0;
                error_seen_s     <= '0';
            else
                if rx_valid_o = '1' then
                    received_s(received_count_s) <= rx_data_o;
                    received_count_s <= received_count_s + 1;
                end if;

                if error_o = '1' then
                    error_seen_s <= '1';
                end if;
            end if;
        end if;
    end process;

    stimulus_p : process
        variable ack_v : boolean;
    begin
        wait for 5 * CLK_PERIOD;
        rst_n_i <= '1';
        wait for 3 * CLK_PERIOD;

        i2c_start(scl_i, master_sda_drive_s);

        assert busy_o = '1'
            report "busy_o did not rise after START"
            severity failure;

        i2c_send_byte(
            scl_i, master_sda_drive_s, sda_s, x"84", ack_v
        );

        assert ack_v
            report "Address was not acknowledged"
            severity failure;

        i2c_send_byte(
            scl_i, master_sda_drive_s, sda_s, x"AA", ack_v
        );

        assert ack_v
            report "First data byte was not acknowledged"
            severity failure;

        i2c_send_byte(
            scl_i, master_sda_drive_s, sda_s, x"55", ack_v
        );

        assert ack_v
            report "Second data byte was not acknowledged"
            severity failure;

        i2c_stop(scl_i, master_sda_drive_s);
        wait for 2 * CLK_PERIOD;

        assert received_count_s = 2
            report "Wrong number of received bytes"
            severity failure;

        assert received_s(0) = x"AA" and
               received_s(1) = x"55"
            report "Received data or byte order is wrong"
            severity failure;

        assert busy_o = '0'
            report "busy_o did not clear after STOP"
            severity failure;

        rst_n_i <= '0';
        wait for 3 * CLK_PERIOD;
        rst_n_i <= '1';
        wait for 3 * CLK_PERIOD;

        i2c_start(scl_i, master_sda_drive_s);

        i2c_send_byte(
            scl_i, master_sda_drive_s, sda_s, x"AA", ack_v
        );

        assert not ack_v
            report "Wrong address was acknowledged"
            severity failure;

        i2c_stop(scl_i, master_sda_drive_s);
        wait for 2 * CLK_PERIOD;

        assert error_seen_s = '1'
            report "Address mismatch did not produce error_o"
            severity failure;

        assert received_count_s = 0
            report "Data was received after an address mismatch"
            severity failure;

        rst_n_i <= '0';
        wait for 3 * CLK_PERIOD;
        rst_n_i <= '1';
        wait for 3 * CLK_PERIOD;

        i2c_start(scl_i, master_sda_drive_s);

        i2c_send_byte(
            scl_i, master_sda_drive_s, sda_s, x"84", ack_v
        );

        assert ack_v
            report "Address was not acknowledged before reset test"
            severity failure;

        for i in 7 downto 4 loop
            i2c_send_bit(
                scl_i,
                master_sda_drive_s,
                PARTIAL_BYTE(i)
            );
        end loop;

        rst_n_i <= '0';
        wait for 3 * CLK_PERIOD;

        assert busy_o = '0'
            report "busy_o did not clear during reset"
            severity failure;

        assert received_count_s = 0
            report "A partial byte was accepted during reset"
            severity failure;

        scl_i <= '1';
        master_sda_drive_s <= '1';
        wait for 2 * CLK_PERIOD;

        rst_n_i <= '1';
        wait for 3 * CLK_PERIOD;

        i2c_start(scl_i, master_sda_drive_s);

        i2c_send_byte(
            scl_i, master_sda_drive_s, sda_s, x"84", ack_v
        );

        assert ack_v
            report "Address was not acknowledged before repeated START"
            severity failure;

        i2c_send_byte(
            scl_i, master_sda_drive_s, sda_s, x"11", ack_v
        );

        assert ack_v
            report "Byte before repeated START was not acknowledged"
            severity failure;

        i2c_start(scl_i, master_sda_drive_s);

        i2c_send_byte(
            scl_i, master_sda_drive_s, sda_s, x"84", ack_v
        );

        assert ack_v
            report "Address after repeated START was not acknowledged"
            severity failure;

        i2c_send_byte(
            scl_i, master_sda_drive_s, sda_s, x"22", ack_v
        );

        assert ack_v
            report "Byte after repeated START was not acknowledged"
            severity failure;

        i2c_stop(scl_i, master_sda_drive_s);
        wait for 2 * CLK_PERIOD;

        assert received_count_s = 2
            report "Wrong byte count after repeated START"
            severity failure;

        assert received_s(0) = x"11" and
               received_s(1) = x"22"
            report "Repeated START data is wrong"
            severity failure;

        report "All tests passed";
        stop;
        wait;
    end process;

end architecture;
