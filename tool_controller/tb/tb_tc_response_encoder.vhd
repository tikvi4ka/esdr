library ieee;
use ieee.std_logic_1164.all;
use work.i2c_pkg.all;

entity tb_tc_response_encoder is
end entity;

architecture testbench of tb_tc_response_encoder is
    signal clk_i         : std_logic := '0';
    signal rst_n_i       : std_logic := '0';
    signal ack_i         : std_logic := '0';
    signal nack_i        : std_logic := '0';
    signal data_i        : std_logic := '0';
    signal error_code_i  : std_logic_vector(7 downto 0) := (others => '0');
    signal data_byte_i   : std_logic_vector(7 downto 0) := (others => '0');
    signal frame_data_o  : frame_t;
    signal frame_len_o   : integer range 0 to 8;
    signal frame_ready_o : std_logic;
begin
    clk_i <= not clk_i after 5 ns;

    dut : entity work.tc_response_encoder
        port map (
            clk_i         => clk_i,
            rst_n_i       => rst_n_i,
            ack_i         => ack_i,
            nack_i        => nack_i,
            data_i        => data_i,
            error_code_i  => error_code_i,
            data_byte_i   => data_byte_i,
            frame_data_o  => frame_data_o,
            frame_len_o   => frame_len_o,
            frame_ready_o => frame_ready_o
        );

    process
    begin
        wait for 20 ns;
        rst_n_i <= '1';

        wait until rising_edge(clk_i);
        ack_i <= '1';
        wait until rising_edge(clk_i);
        wait for 1 ns;

        assert frame_ready_o = '1' severity failure;
        assert frame_len_o = 4 severity failure;
        assert frame_data_o(0) = x"AA" severity failure;
        assert frame_data_o(1) = x"01" severity failure;
        assert frame_data_o(2) = x"81" severity failure;
        assert frame_data_o(3) = x"9B" severity failure;

        ack_i <= '0';
        nack_i <= '1';
        error_code_i <= x"06";
        wait until rising_edge(clk_i);
        wait for 1 ns;

        assert frame_ready_o = '1' severity failure;
        assert frame_len_o = 5 severity failure;
        assert frame_data_o(0) = x"AA" severity failure;
        assert frame_data_o(1) = x"02" severity failure;
        assert frame_data_o(2) = x"82" severity failure;
        assert frame_data_o(3) = x"06" severity failure;
        assert frame_data_o(4) = x"58" severity failure;

        nack_i <= '0';
        data_i <= '1';
        data_byte_i <= x"5A";
        wait until rising_edge(clk_i);
        wait for 1 ns;

        assert frame_ready_o = '1' severity failure;
        assert frame_len_o = 5 severity failure;
        assert frame_data_o(0) = x"AA" severity failure;
        assert frame_data_o(1) = x"02" severity failure;
        assert frame_data_o(2) = x"83" severity failure;
        assert frame_data_o(3) = x"5A" severity failure;
        assert frame_data_o(4) = x"DE" severity failure;

        data_i <= '0';
        wait until rising_edge(clk_i);
        wait for 1 ns;

        assert frame_ready_o = '0' severity failure;

        report "All tests passed";
        std.env.stop;
        wait;
    end process;
end architecture;
