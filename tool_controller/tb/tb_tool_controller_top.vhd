library ieee;
use ieee.std_logic_1164.all;

entity tb_tool_controller_top is
end entity;

architecture testbench of tb_tool_controller_top is
    constant C_BIT_TIME : time := 100 ns;

    signal clk_i              : std_logic := '0';
    signal rst_n_i            : std_logic := '0';
    signal i2c_scl_i          : std_logic := '1';
    signal master_sda_drive_s : std_logic := '1';
    signal tc_sda_drive_s     : std_logic;
    signal i2c_sda_s          : std_logic;
    signal dig_in_i           : std_logic_vector(7 downto 0) := x"A5";
    signal dig_out_o          : std_logic_vector(7 downto 0);
    signal analog_in_i        : real_vector(3 downto 0) := (others => 0.0);
    signal pwm1_a_o           : std_logic;
    signal pwm1_b_o           : std_logic;
    signal pwm1_c_o           : std_logic;
    signal pwm2_a_o           : std_logic;
    signal pwm2_b_o           : std_logic;
    signal pwm2_c_o           : std_logic;

    procedure i2c_start(
        signal scl       : out std_logic;
        signal sda_drive : out std_logic
    ) is
    begin
        sda_drive <= '1';
        scl <= '1';
        wait for C_BIT_TIME;
        sda_drive <= '0';
        wait for C_BIT_TIME;
        scl <= '0';
        wait for C_BIT_TIME;
    end procedure;

    procedure i2c_stop(
        signal scl       : out std_logic;
        signal sda_drive : out std_logic
    ) is
    begin
        sda_drive <= '0';
        scl <= '0';
        wait for C_BIT_TIME;
        scl <= '1';
        wait for C_BIT_TIME;
        sda_drive <= '1';
        wait for C_BIT_TIME;
    end procedure;

    procedure i2c_write_byte(
        signal scl       : out std_logic;
        signal sda_drive : out std_logic;
        signal sda_bus   : in  std_logic;
        constant value   : in  std_logic_vector(7 downto 0)
    ) is
    begin
        for i in 7 downto 0 loop
            sda_drive <= value(i);
            wait for C_BIT_TIME;
            scl <= '1';
            wait for C_BIT_TIME;
            scl <= '0';
            wait for C_BIT_TIME;
        end loop;

        sda_drive <= '1';
        wait for C_BIT_TIME;
        scl <= '1';
        wait for C_BIT_TIME / 2;
        assert sda_bus = '0' severity failure;
        wait for C_BIT_TIME / 2;
        scl <= '0';
        wait for C_BIT_TIME;
    end procedure;

    procedure i2c_read_byte(
        signal scl       : out std_logic;
        signal sda_drive : out std_logic;
        signal sda_bus   : in  std_logic;
        constant ack     : in  std_logic;
        variable value   : out std_logic_vector(7 downto 0)
    ) is
    begin
        sda_drive <= '1';

        for i in 7 downto 0 loop
            wait for C_BIT_TIME;
            scl <= '1';
            wait for C_BIT_TIME / 2;
            value(i) := sda_bus;
            wait for C_BIT_TIME / 2;
            scl <= '0';
            wait for C_BIT_TIME;
        end loop;

        sda_drive <= ack;
        wait for C_BIT_TIME;
        scl <= '1';
        wait for C_BIT_TIME;
        scl <= '0';
        wait for C_BIT_TIME;
        sda_drive <= '1';
    end procedure;
begin
    clk_i <= not clk_i after 5 ns;
    i2c_sda_s <= '0' when master_sda_drive_s = '0' or tc_sda_drive_s = '0'
                 else '1';

    dut : entity work.tool_controller_top
        port map (
            clk_i           => clk_i,
            rst_n_i         => rst_n_i,
            i2c_scl_i       => i2c_scl_i,
            i2c_sda_i       => i2c_sda_s,
            i2c_sda_drive_o => tc_sda_drive_s,
            dig_in_i        => dig_in_i,
            dig_out_o       => dig_out_o,
            analog_in_i     => analog_in_i,
            pwm1_a_o        => pwm1_a_o,
            pwm1_b_o        => pwm1_b_o,
            pwm1_c_o        => pwm1_c_o,
            pwm2_a_o        => pwm2_a_o,
            pwm2_b_o        => pwm2_b_o,
            pwm2_c_o        => pwm2_c_o
        );

    process
        variable response0_v : std_logic_vector(7 downto 0);
        variable response1_v : std_logic_vector(7 downto 0);
        variable response2_v : std_logic_vector(7 downto 0);
        variable response3_v : std_logic_vector(7 downto 0);
    begin
        wait for 50 ns;
        rst_n_i <= '1';
        wait for 100 ns;

        i2c_start(i2c_scl_i, master_sda_drive_s);
        i2c_write_byte(i2c_scl_i, master_sda_drive_s, i2c_sda_s, x"84");
        i2c_write_byte(i2c_scl_i, master_sda_drive_s, i2c_sda_s, x"AA");
        i2c_write_byte(i2c_scl_i, master_sda_drive_s, i2c_sda_s, x"02");
        i2c_write_byte(i2c_scl_i, master_sda_drive_s, i2c_sda_s, x"20");
        i2c_write_byte(i2c_scl_i, master_sda_drive_s, i2c_sda_s, x"05");
        i2c_write_byte(i2c_scl_i, master_sda_drive_s, i2c_sda_s, x"63");
        i2c_stop(i2c_scl_i, master_sda_drive_s);
        wait for 200 ns;

        assert dig_out_o = x"05" severity failure;

        i2c_start(i2c_scl_i, master_sda_drive_s);
        i2c_write_byte(i2c_scl_i, master_sda_drive_s, i2c_sda_s, x"85");
        i2c_read_byte(i2c_scl_i, master_sda_drive_s, i2c_sda_s, '0', response0_v);
        i2c_read_byte(i2c_scl_i, master_sda_drive_s, i2c_sda_s, '0', response1_v);
        i2c_read_byte(i2c_scl_i, master_sda_drive_s, i2c_sda_s, '0', response2_v);
        i2c_read_byte(i2c_scl_i, master_sda_drive_s, i2c_sda_s, '1', response3_v);
        i2c_stop(i2c_scl_i, master_sda_drive_s);

        assert response0_v = x"AA" severity failure;
        assert response1_v = x"01" severity failure;
        assert response2_v = x"81" severity failure;
        assert response3_v = x"9B" severity failure;

        report "All tests passed";
        std.env.stop;
        wait;
    end process;
end architecture;
