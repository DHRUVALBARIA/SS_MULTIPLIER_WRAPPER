library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;
use work.msdf_mul_pkg_r2_tb.all;

entity tb_sd_digit_fifo_r2 is
end entity;

architecture tb of tb_sd_digit_fifo_r2 is
  constant CLK_PERIOD : time := 10 ns;
  constant DEPTH_C    : integer := 8;

  signal clk   : std_logic := '0';
  signal rst_n : std_logic := '0';
  signal ce    : std_logic := '1';

  signal push  : std_logic := '0';
  signal pop   : std_logic := '0';
  signal din   : sd_digit_t := SD_ZERO;

  signal dout    : sd_digit_t;
  signal empty   : std_logic;
  signal full    : std_logic;
  signal count   : integer range 0 to DEPTH_C;
  signal push_ok : std_logic;
  signal pop_ok  : std_logic;

  -- TB reference queue.
  -- Note: indices head/tail are NOT modulo wrapped; TB relies on bounded run length.
  type int_q_t is array(0 to 1023) of integer;

begin
  clk <= not clk after CLK_PERIOD/2;

  dut : entity work.sd_digit_fifo_r2
    generic map ( DEPTH => DEPTH_C )
    port map (
      clk     => clk,
      rst_n   => rst_n,
      ce      => ce,
      push    => push,
      din     => din,
      pop     => pop,
      dout    => dout,
      empty   => empty,
      full    => full,
      count   => count,
      push_ok => push_ok,
      pop_ok  => pop_ok
    );

  stim : process
    -- Reference queue bookkeeping
    variable head : integer := 0;
    variable tail : integer := 0;
    variable used : integer := 0;

    variable qv : int_q_t := (others => 0);

    variable seed : integer := 12345;

    -- Deterministic PRNG (TB-only, repeatable)
    function next_seed(s : integer) return integer is
    begin
      return (s * 1103515245 + 12345) mod 2147483647;
    end function;

    -- Map seed to digit in {-1,0,+1}
    function rand3(s : integer) return integer is
    begin
      return (s mod 3) - 1;
    end function;

    procedure tick is
    begin
      wait until rising_edge(clk);
      wait for 1 ns; -- observe registered outputs safely
    end procedure;

    procedure reset_all is
    begin
      -- Synchronous reset protocol for DUT
      rst_n <= '0';
      ce    <= '1';
      push  <= '0';
      pop   <= '0';
      din   <= SD_ZERO;
      tick; tick;
      rst_n <= '1';
      tick;

      -- Reset TB model
      head := 0; tail := 0; used := 0;
    end procedure;

    -- TB model push/pop (matches DUT semantics: pop then push in a cycle)
    procedure model_push(v : integer) is
    begin
      qv(tail) := v;
      tail := tail + 1;
      used := used + 1;
    end procedure;

    procedure model_pop(exp_v : out integer) is
    begin
      exp_v := qv(head);
      head := head + 1;
      used := used - 1;
    end procedure;

    variable exp_pop  : integer;
    variable got      : integer;

    variable ce_mode  : integer;
    variable ce_en    : std_logic;

    variable act_push : std_logic;
    variable act_pop  : std_logic;
    variable di       : integer;

    -- Expected accepts computed from CURRENT used count (pre-cycle),
    -- matching the DUT contract:
    --   pop_ok: ce=1 and pop=1 and used>0
    --   push_ok: ce=1 and push=1 and (used<DEPTH or pop_ok=1)
    variable exp_pop_ok  : std_logic;
    variable exp_push_ok : std_logic;

  begin
    reset_all;

    ------------------------------------------------------------------
    -- 1) Deterministic fill: push DEPTH items, verify count tracking.
    ------------------------------------------------------------------
    for i in 1 to DEPTH_C loop
      push <= '1';
      pop  <= '0';
      din  <= to_sd_digit(((i mod 3) - 1));
      tick;

      -- push_ok is a registered pulse, so model updates after tick
      if push_ok = '1' then
        model_push(sd_to_integer(din));
      end if;

      if used /= count then
        assert false report "TB ERROR: count mismatch in fill" severity failure;
      end if;
    end loop;

    if full /= '1' then
      assert false report "TB ERROR: full not asserted after fill" severity failure;
    end if;

    ------------------------------------------------------------------
    -- 2) Deterministic drain: pop DEPTH items, verify count tracking.
    ------------------------------------------------------------------
    for i in 1 to DEPTH_C loop
      push <= '0';
      pop  <= '1';
      tick;

      if pop_ok = '1' then
        model_pop(exp_pop);
      end if;

      if used /= count then
        assert false report "TB ERROR: count mismatch in drain" severity failure;
      end if;
    end loop;

    if empty /= '1' then
      assert false report "TB ERROR: empty not asserted after drain" severity failure;
    end if;

    ------------------------------------------------------------------
    -- 3) Random stress with ce stalls:
    --    Validate:
    --      . accept pulses match expected contract
    --      . no accept pulses when ce=0
    --      . ordering via peek-before-pop check on dout
    --      . count / empty / full coherence
    ------------------------------------------------------------------
    for k in 1 to 500 loop
      seed := next_seed(seed);
      ce_mode := seed mod 4;
      if ce_mode = 0 then ce_en := '0'; else ce_en := '1'; end if;
      ce <= ce_en;

      seed := next_seed(seed);
      if (seed mod 3) /= 0 then act_push := '1'; else act_push := '0'; end if;

      seed := next_seed(seed);
      if (seed mod 3) = 0 then act_pop := '1'; else act_pop := '0'; end if;

      di := rand3(seed);
      din <= to_sd_digit(di);

      push <= act_push;
      pop  <= act_pop;

      -- Expected accept logic based on CURRENT used (pre-cycle)
      if (ce_en = '1') and (act_pop = '1') and (used > 0) then
        exp_pop_ok := '1';
      else
        exp_pop_ok := '0';
      end if;

      -- push allowed if not full OR full-but-popping-same-cycle
      if (ce_en = '1') and (act_push = '1') and ((used < DEPTH_C) or (exp_pop_ok = '1')) then
        exp_push_ok := '1';
      else
        exp_push_ok := '0';
      end if;

      -- Peek check BEFORE tick:
      -- If a pop will be accepted, dout must equal the model front.
      -- This matches DUT intent: dout is a registered "peek" of rd_ptr.
      if exp_pop_ok = '1' then
        got := sd_to_integer(dout);
        if got /= qv(head) then
          assert false report "TB ERROR: peek/dout mismatch vs model front" severity failure;
        end if;
      end if;

      tick;

      -- Pulses must match expected accept conditions
      if push_ok /= exp_push_ok then
        assert false report "TB ERROR: push_ok mismatch vs expected accept" severity failure;
      end if;
      if pop_ok /= exp_pop_ok then
        assert false report "TB ERROR: pop_ok mismatch vs expected accept" severity failure;
      end if;

      -- If ce=0, pulses must remain 0
      if ce_en = '0' then
        if (push_ok /= '0') or (pop_ok /= '0') then
          assert false report "TB ERROR: ok pulse asserted while ce=0" severity failure;
        end if;
      end if;

      -- Update model on accepted ops (order: pop then push like DUT)
      if exp_pop_ok = '1' then
        model_pop(exp_pop);
      end if;
      if exp_push_ok = '1' then
        model_push(di);
      end if;

      if used /= count then
        assert false report "TB ERROR: count mismatch in random stress" severity failure;
      end if;

      -- empty/full sanity after update
      if (used = 0) and (empty /= '1') then
        assert false report "TB ERROR: empty flag wrong" severity failure;
      end if;
      if (used = DEPTH_C) and (full /= '1') then
        assert false report "TB ERROR: full flag wrong" severity failure;
      end if;

    end loop;

    report "TB PASSED: sd_digit_fifo_r2 ordering + count + accept pulses + ce-stall behavior OK"
      severity note;

    wait;
  end process;

end architecture;