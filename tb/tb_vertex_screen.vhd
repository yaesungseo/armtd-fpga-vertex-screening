library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.std_logic_textio.all;
use std.textio.all;
use work.vertex_types.all;

entity tb_vertex_screen is end;
architecture test of tb_vertex_screen is
  signal clk,rst,start,bias_valid,term_valid,busy,bias_ready,term_ready,out_valid,fault : std_logic := '0';
  signal joints : unsigned(2 downto 0) := (others=>'0');
  signal row_count : unsigned(15 downto 0) := (others=>'0');
  signal term_count : unsigned(8 downto 0) := (others=>'0');
  signal bias,coefficient : signed(31 downto 0) := (others=>'0');
  signal dependency_mask : unsigned(5 downto 0) := (others=>'0');
  signal keep_raw,keep_guarded : std_logic_vector(63 downto 0);
  signal margins : margins_t;
  signal done : std_logic := '0';
begin
  dut: entity work.vertex_screen port map(clk,rst,start,joints,row_count,term_count,
    bias,bias_valid,coefficient,dependency_mask,term_valid,busy,bias_ready,term_ready,
    out_valid,fault,keep_raw,keep_guarded,margins);
  clocking: process
  begin
    while done='0' loop clk<='0'; wait for 5 ns; clk<='1'; wait for 5 ns; end loop;
    wait;
  end process;
  watchdog: process
  begin
    wait until done='1' for 100 ms;
    assert done='1' report "TIMEOUT" severity failure;
    wait;
  end process;
  stimulus: process
    file vectors : text open read_mode is "vectors.txt";
    variable ln : line;
    variable total,n,r,d,gap,bubbles : integer;
    variable word32 : std_logic_vector(31 downto 0);
    variable mask8 : std_logic_vector(7 downto 0);
    variable word48 : std_logic_vector(47 downto 0);
    variable expected_raw,expected_guarded : std_logic_vector(63 downto 0);
    variable started_at : time;
    procedure edge is
    begin wait until rising_edge(clk); wait for 1 ns; end procedure;
    procedure setup_request(nj,nr,nd : natural) is
    begin
      wait until falling_edge(clk);
      start<='1'; joints<=to_unsigned(nj,3); row_count<=to_unsigned(nr,16);
      term_count<=to_unsigned(nd,9); bias_valid<='0'; term_valid<='0';
      edge;
    end procedure;
  begin
    rst<='1'; edge;
    assert out_valid='0' and busy='0' and fault='0' severity failure;
    wait until falling_edge(clk); rst<='0'; bias_valid<='1'; term_valid<='1'; edge;
    assert out_valid='0' and busy='0' report "accepted unsolicited data" severity failure;
    setup_request(7,1,1);
    assert fault='1' and busy='0' and out_valid='0' report "invalid joint count not rejected" severity failure;
    setup_request(2,0,1);
    assert fault='1' and busy='0' and out_valid='0' report "empty row count not rejected" severity failure;
    setup_request(1,1,1);
    wait until falling_edge(clk); start<='0'; bias_valid<='1'; bias<=(others=>'0'); edge;
    wait until falling_edge(clk); bias_valid<='0'; term_valid<='1'; dependency_mask<=to_unsigned(2,6); edge;
    assert fault='1' and busy='0' and out_valid='0' report "invalid mask not rejected" severity failure;
    -- Partial accumulation must be discarded on reset.
    setup_request(2,1,2);
    wait until falling_edge(clk); start<='0'; bias_valid<='1'; bias<=to_signed(7,32); edge;
    wait until falling_edge(clk); bias_valid<='0'; term_valid<='1';
    coefficient<=to_signed(123,32); dependency_mask<=to_unsigned(1,6); edge;
    assert busy='1' and out_valid='0' severity failure;
    wait until falling_edge(clk); rst<='1'; start<='1'; edge;
    assert busy='0' and out_valid='0' and fault='0' severity failure;
    for v in 0 to 63 loop assert margins(v)=0 severity failure; end loop;
    wait until falling_edge(clk); rst<='0'; start<='0'; bias_valid<='0'; term_valid<='0'; edge;
    readline(vectors,ln); read(ln,total); assert total>0 severity failure;
    for test_id in 1 to total loop
      readline(vectors,ln); read(ln,n); read(ln,r); read(ln,d);
      hread(ln,expected_raw); hread(ln,expected_guarded);
      setup_request(n,r,d); started_at:=now; bubbles:=0;
      assert busy='1' and bias_ready='1' and term_ready='0' and out_valid='0' and fault='0' severity failure;
      for row_id in 1 to r loop
        readline(vectors,ln); hread(ln,word32); read(ln,gap);
        for k in 1 to gap loop
          wait until falling_edge(clk); bias_valid<='0'; term_valid<='1'; start<='0'; edge;
          assert bias_ready='1' and term_ready='0' and out_valid='0' and fault='0'
            report "row bias stall failed" severity failure;
          bubbles:=bubbles+1;
        end loop;
        wait until falling_edge(clk);
        -- Busy starts are ignored; wrong-channel term_valid must also be ignored.
        start<='1'; joints<=to_unsigned(7,3); row_count<=(others=>'0'); term_count<=(others=>'0');
        bias_valid<='1'; bias<=signed(word32); term_valid<='1'; edge;
        assert out_valid='0' and fault='0' severity failure;
        for term_id in 1 to d loop
          readline(vectors,ln); hread(ln,word32); hread(ln,mask8); read(ln,gap);
          for k in 1 to gap loop
            wait until falling_edge(clk); start<='0'; term_valid<='0'; bias_valid<='1'; edge;
            assert term_ready='1' and bias_ready='0' and out_valid='0' and fault='0'
              report "term stall failed" severity failure;
            bubbles:=bubbles+1;
          end loop;
          wait until falling_edge(clk); start<='0'; term_valid<='1'; bias_valid<='1';
          coefficient<=signed(word32); dependency_mask<=unsigned(mask8(5 downto 0)); edge;
          assert out_valid='0' and fault='0' report "unexpected premature result" severity failure;
        end loop;
      end loop;
      wait until falling_edge(clk); start<='0'; bias_valid<='0'; term_valid<='0'; edge;
      assert out_valid='1' and fault='0' and busy='0' report "missing result" severity failure;
      assert now-started_at=(r*(d+1)+1+bubbles)*10 ns report "cycle count mismatch" severity failure;
      assert keep_raw=expected_raw and keep_guarded=expected_guarded
        report "keep bits mismatch case " & integer'image(test_id) severity failure;
      for v in 0 to 2**n-1 loop
        readline(vectors,ln); hread(ln,word48);
        assert margins(v)=signed(word48)
          report "margin mismatch case " & integer'image(test_id) & " vertex " & integer'image(v) severity failure;
      end loop;
      for v in 2**n to 63 loop assert margins(v)=0 report "inactive lane not zero" severity failure; end loop;
      -- Half the cases immediately start the next transaction, others test hold.
      if test_id mod 2=0 then
        wait until falling_edge(clk); edge;
        assert out_valid='0' and keep_raw=expected_raw and keep_guarded=expected_guarded
          report "output valid/hold failed" severity failure;
      end if;
    end loop;
    assert endfile(vectors) report "unread vectors" severity failure;
    report "PASS: " & integer'image(total) & " vertex cases; all margins, keep bits, cycles and protocol assertions" severity note;
    done<='1'; wait;
  end process;
end architecture;
