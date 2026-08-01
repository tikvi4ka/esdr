library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity uart_tx is
    port (
        clk         : in  std_logic;
        rst         : in  std_logic;
        send_ack    : in  std_logic;
        send_nack   : in  std_logic;
        send_status : in  std_logic;
        sys_state   : in  std_logic_vector(7 downto 0);
        active_seq  : in  std_logic_vector(7 downto 0);
        error_code  : in  std_logic_vector(7 downto 0);
        tool_flags  : in  std_logic_vector(7 downto 0);
        nack_error  : in  std_logic_vector(7 downto 0);

        tx_pin      : out std_logic;
        tx_en       : out std_logic;
        tx_busy     : out std_logic
    );
end entity uart_tx;

architecture rtl of uart_tx is

constant CLKS_PER_BIT : integer := 434;

constant LEN_ACK    : integer := 4;   
constant LEN_NACK   : integer := 5;   
constant LEN_STATUS : integer := 8;   

    function crc8(crc_in : std_logic_vector(7 downto 0);
                    data   : std_logic_vector(7 downto 0))
                    return std_logic_vector is
        variable crc : std_logic_vector(7 downto 0);
    begin
        crc := crc_in xor data;
        for i in 0 to 7 loop
            if crc(7) = '1' then
                crc := (crc(6 downto 0) & '0') xor x"07";
            else
                crc := crc(6 downto 0) & '0';
            end if;
        end loop;
        return crc;
    end function;

	--handshake signals
    signal byte_ready : std_logic := '0';
    signal byte_ack   : std_logic := '0';
    signal byte_data  : std_logic_vector(7 downto 0) := (others => '0');

    -- FSM 1 for frame
    type frame_state_t is (F_IDLE, F_LOAD, F_PREPARE_BYTE, F_SEND_BYTE, F_WAIT_ACK, F_NEXT_BYTE);
    signal frame_state : frame_state_t := F_IDLE;

    type frame_t is array(0 to 7) of std_logic_vector(7 downto 0);
    signal frame     : frame_t    := (others => (others => '0'));
    signal frame_len : integer range 0 to 8 := 0;
    signal byte_idx  : integer range 0 to 8 := 0;

    type send_req_t is (NONE, ACK, NACK, STATUS);
    signal send_req : send_req_t := NONE;

    -- FSM 2 for bits
    type bit_state_t is (B_IDLE, B_START, B_DATA, B_STOP, B_ACK_RELEASE);
    signal bit_state : bit_state_t := B_IDLE;

    signal shift_reg  : std_logic_vector(7 downto 0) := (others => '0');
    signal bit_index  : integer range 0 to 7 := 0;
    signal clk_count  : integer range 0 to CLKS_PER_BIT - 1 := 0;

    signal tx_pin_r   : std_logic := '1';

begin

    tx_pin  <= tx_pin_r;
    
    tx_busy <= '0' when (frame_state = F_IDLE and bit_state = B_IDLE) else '1';
    
    tx_en   <= '0' when (bit_state = B_IDLE) else '1'; 

    process(clk)
        variable tmp_crc : std_logic_vector(7 downto 0);
    begin
        if rising_edge(clk) then
            if rst = '1' then
                frame_state <= F_IDLE;
                send_req    <= NONE;
                byte_idx    <= 0;
                frame_len   <= 0;
                byte_ready  <= '0';
                byte_data   <= (others => '0');
            else
                case frame_state is

                    when F_IDLE =>
                        byte_ready <= '0';
                        byte_idx   <= 0;
                        if send_status = '1' then
                            send_req    <= STATUS;
                            frame_state <= F_LOAD;
                        elsif send_nack = '1' then
                            send_req    <= NACK;
                            frame_state <= F_LOAD;
                        elsif send_ack = '1' then
                            send_req    <= ACK;
                            frame_state <= F_LOAD;
                        end if;

                    when F_LOAD =>
                        tmp_crc := x"00";  
                        case send_req is
                            when ACK =>
                                frame(0)  <= x"AA";           
                                frame(1)  <= x"01";           
                                frame(2)  <= x"81";           
                                tmp_crc   := crc8(tmp_crc, x"01");
                                tmp_crc   := crc8(tmp_crc, x"81");
                                frame(3)  <= tmp_crc;         
                                frame_len <= LEN_ACK;         

                            when NACK =>
                                frame(0)  <= x"AA";
                                frame(1)  <= x"02";
                                frame(2)  <= x"82";           
                                frame(3)  <= nack_error;      
                                tmp_crc   := crc8(tmp_crc, x"02");
                                tmp_crc   := crc8(tmp_crc, x"82");
                                tmp_crc   := crc8(tmp_crc, nack_error);
                                frame(4)  <= tmp_crc;
                                frame_len <= LEN_NACK;        

                            when STATUS =>
                                frame(0)  <= x"AA";
                                frame(1)  <= x"05";
                                frame(2)  <= x"80";           
                                frame(3)  <= sys_state;
                                frame(4)  <= active_seq;
                                frame(5)  <= error_code;
                                frame(6)  <= tool_flags;
                                tmp_crc   := crc8(tmp_crc, x"05");
                                tmp_crc   := crc8(tmp_crc, x"80");
                                tmp_crc   := crc8(tmp_crc, sys_state);
                                tmp_crc   := crc8(tmp_crc, active_seq);
                                tmp_crc   := crc8(tmp_crc, error_code);
                                tmp_crc   := crc8(tmp_crc, tool_flags);
                                frame(7)  <= tmp_crc;
                                frame_len <= LEN_STATUS;      

                            when others => null;
                        end case;

                        send_req    <= NONE;   
                        frame_state <= F_PREPARE_BYTE;  

                    -- state for safety: allows array data to settle into byte_data register
                    when F_PREPARE_BYTE =>
                        if byte_idx < frame_len then
                            byte_data   <= frame(byte_idx);
                            frame_state <= F_SEND_BYTE;
                        else
                            frame_state <= F_IDLE;       
                        end if;

                    when F_SEND_BYTE =>
                        byte_ready  <= '1';          
                        if byte_ack = '1' then       
                            byte_ready  <= '0';      
                            frame_state <= F_WAIT_ACK;
                        end if;

                    when F_WAIT_ACK =>
                        if byte_ack = '0' then       
                            frame_state <= F_NEXT_BYTE;
                        end if;

                    when F_NEXT_BYTE =>
                        byte_idx    <= byte_idx + 1;
                        frame_state <= F_PREPARE_BYTE;

                end case;
            end if;
        end if;
    end process;

    process(clk)
    begin
        if rising_edge(clk) then
            if rst = '1' then
                bit_state <= B_IDLE;
                tx_pin_r  <= '1';   
                clk_count <= 0;
                bit_index <= 0;
                byte_ack  <= '0';
                shift_reg <= (others => '0');
            else
                case bit_state is

                    when B_IDLE =>
                        tx_pin_r <= '1';
                        byte_ack <= '0';
                        if byte_ready = '1' then
                            shift_reg <= byte_data;  
                            byte_ack  <= '1';       
                            bit_index <= 0;          
                            clk_count <= 0;
                            bit_state <= B_START;
                        end if;

                    when B_START =>
                        tx_pin_r <= '0';
                        if clk_count = CLKS_PER_BIT - 1 then
                            clk_count <= 0;
                            bit_state <= B_DATA;
                        else
                            clk_count <= clk_count + 1;
                        end if;

                    when B_DATA =>
                        tx_pin_r <= shift_reg(0);   

                        if clk_count = CLKS_PER_BIT - 1 then
                            clk_count <= 0;
                            shift_reg <= '0' & shift_reg(7 downto 1);

                            if bit_index = 7 then
                                bit_state <= B_STOP;   
                            else
                                bit_index <= bit_index + 1;
                            end if;
                        else
                            clk_count <= clk_count + 1;
                        end if;

                    when B_STOP =>
                        tx_pin_r <= '1';
                        if clk_count = CLKS_PER_BIT - 1 then
                            clk_count <= 0;
                            bit_state <= B_ACK_RELEASE;
                        else
                            clk_count <= clk_count + 1;
                        end if;

                    when B_ACK_RELEASE =>
                        byte_ack <= '1';             
                        if byte_ready = '0' then     
                            byte_ack  <= '0';       
                            bit_state <= B_IDLE;    
                        end if;

                end case;
            end if;
        end if;
    end process;

end architecture rtl;