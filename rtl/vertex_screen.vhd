library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.vertex_types.all;

-- 64 parallel parameter-cube vertex lanes. No floating point or multipliers.
-- Signed 32-bit A,b have 24 fractional bits. Margins retain that scale in 48 bits.
entity vertex_screen is
  port (
    clk, rst, start : in std_logic;
    joints : in unsigned(2 downto 0); -- 0..6 (7 rejected)
    row_count : in unsigned(15 downto 0); -- 1..65535 (0 rejected)
    term_count : in unsigned(8 downto 0); -- 0..511, constant for all rows
    bias : in signed(31 downto 0);
    bias_valid : in std_logic;
    coefficient : in signed(31 downto 0);
    dependency_mask : in unsigned(5 downto 0);
    term_valid : in std_logic;
    busy, bias_ready, term_ready : out std_logic;
    out_valid, fault : out std_logic;
    keep_raw, keep_guarded : out std_logic_vector(63 downto 0);
    margins : out margins_t
  );
end entity;

architecture rtl of vertex_screen is
  type state_t is (idle, row_bias, terms, report_result);
  signal state : state_t := idle;
  signal lanes : integer range 1 to 64 := 1;
  signal rows_left : unsigned(15 downto 0) := (others=>'0');
  signal width, terms_left : unsigned(8 downto 0) := (others=>'0');
  signal acc, maxima : margins_t := (others=>(others=>'0'));
  signal guard : signed(47 downto 0) := (others=>'0');
  constant LOWEST : signed(47 downto 0) := x"800000000000";
  function negative_term(vertex : natural; mask : unsigned(5 downto 0)) return boolean is
    variable bits : unsigned(5 downto 0);
    variable parity : std_logic := '0';
  begin
    bits := to_unsigned(vertex,6) and mask;
    for k in 0 to 5 loop parity := parity xor bits(k); end loop;
    return parity='1';
  end function;
begin
  busy <= '0' when state=idle else '1';
  bias_ready <= '1' when state=row_bias and rst='0' else '0';
  term_ready <= '1' when state=terms and rst='0' else '0';
  margins <= maxima;
  process(clk)
    variable value : signed(47 downto 0);
  begin
    if rising_edge(clk) then
      if rst='1' then
        state<=idle; lanes<=1; rows_left<=(others=>'0');
        width<=(others=>'0'); terms_left<=(others=>'0'); guard<=(others=>'0');
        acc<=(others=>(others=>'0')); maxima<=(others=>(others=>'0'));
        out_valid<='0'; fault<='0'; keep_raw<=(others=>'0'); keep_guarded<=(others=>'0');
      else
        out_valid<='0'; fault<='0';
        case state is
          when idle =>
            if start='1' then
              if joints>6 or row_count=0 then
                fault<='1';
              else
                lanes<=2**to_integer(joints); rows_left<=row_count; width<=term_count;
                guard<=to_signed((to_integer(term_count)+2)/2,48);
                for v in 0 to 63 loop
                  if v < 2**to_integer(joints) then maxima(v)<=LOWEST;
                  else maxima(v)<=(others=>'0'); end if;
                end loop;
                keep_raw<=(others=>'0'); keep_guarded<=(others=>'0');
                state<=row_bias;
              end if;
            end if;
          when row_bias =>
            if bias_valid='1' then
              value := -resize(bias,48); -- widen before negating most-negative input
              for v in 0 to 63 loop
                if v<lanes then
                  acc(v)<=value;
                  if width=0 and value>maxima(v) then maxima(v)<=value; end if;
                end if;
              end loop;
              if width=0 then
                if rows_left=1 then state<=report_result;
                else rows_left<=rows_left-1; end if;
              else
                terms_left<=width; state<=terms;
              end if;
            end if;
          when terms =>
            if term_valid='1' then
              if to_integer(dependency_mask)>=lanes then
                fault<='1'; state<=idle; -- unsupported dependency aborts; no result valid
              else
                for v in 0 to 63 loop
                  if v<lanes then
                    if negative_term(v,dependency_mask) then
                      value:=acc(v)-resize(coefficient,48);
                    else
                      value:=acc(v)+resize(coefficient,48);
                    end if;
                    acc(v)<=value;
                    if terms_left=1 and value>maxima(v) then maxima(v)<=value; end if;
                  end if;
                end loop;
                if terms_left=1 then
                  if rows_left=1 then state<=report_result;
                  else rows_left<=rows_left-1; state<=row_bias; end if;
                else terms_left<=terms_left-1; end if;
              end if;
            end if;
          when report_result =>
            for v in 0 to 63 loop
              if v<lanes and maxima(v)<=0 then keep_raw(v)<='1';
              else keep_raw(v)<='0'; end if;
              if v<lanes and maxima(v)<=guard then keep_guarded(v)<='1';
              else keep_guarded(v)<='0'; end if;
            end loop;
            out_valid<='1'; state<=idle;
        end case;
      end if;
    end if;
  end process;
end architecture;
