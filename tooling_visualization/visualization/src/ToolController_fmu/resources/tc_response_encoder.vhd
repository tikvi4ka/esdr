library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.i2c_pkg.all;

entity tc_response_encoder is
    port (
        clk_i          : in  std_logic;
        rst_n_i        : in  std_logic;
        ack_i          : in  std_logic;
        nack_i         : in  std_logic;
        data_i         : in  std_logic;
        error_code_i   : in  std_logic_vector(7 downto 0);
        data_byte_i    : in  std_logic_vector(7 downto 0);
        frame_data_o   : out frame_t;
        frame_len_o    : out integer range 0 to 8;
        frame_ready_o  : out std_logic
    );
end entity tc_response_encoder;

architecture rtl of tc_response_encoder is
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
    process(clk_i)
        variable frame_v : frame_t;
        variable crc_v   : std_logic_vector(7 downto 0);
    begin
        if rising_edge(clk_i) then
            if rst_n_i = '0' then
                frame_data_o  <= (others => (others => '0'));
                frame_len_o   <= 0;
                frame_ready_o <= '0';
            else
                frame_ready_o <= '0';
                frame_v := (others => (others => '0'));

                if nack_i = '1' then
                    crc_v := crc8_update(x"00", x"02");
                    crc_v := crc8_update(crc_v, x"82");
                    crc_v := crc8_update(crc_v, error_code_i);

                    frame_v(0) := x"AA";
                    frame_v(1) := x"02";
                    frame_v(2) := x"82";
                    frame_v(3) := error_code_i;
                    frame_v(4) := crc_v;

                    frame_data_o  <= frame_v;
                    frame_len_o   <= 5;
                    frame_ready_o <= '1';

                elsif data_i = '1' then
                    crc_v := crc8_update(x"00", x"02");
                    crc_v := crc8_update(crc_v, x"83");
                    crc_v := crc8_update(crc_v, data_byte_i);

                    frame_v(0) := x"AA";
                    frame_v(1) := x"02";
                    frame_v(2) := x"83";
                    frame_v(3) := data_byte_i;
                    frame_v(4) := crc_v;

                    frame_data_o  <= frame_v;
                    frame_len_o   <= 5;
                    frame_ready_o <= '1';

                elsif ack_i = '1' then
                    crc_v := crc8_update(x"00", x"01");
                    crc_v := crc8_update(crc_v, x"81");

                    frame_v(0) := x"AA";
                    frame_v(1) := x"01";
                    frame_v(2) := x"81";
                    frame_v(3) := crc_v;

                    frame_data_o  <= frame_v;
                    frame_len_o   <= 4;
                    frame_ready_o <= '1';
                end if;
            end if;
        end if;
    end process;
end architecture rtl;
