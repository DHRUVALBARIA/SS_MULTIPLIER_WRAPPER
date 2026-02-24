library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;
use work.msdf_mul_pkg_r2_tb.all;

-- ============================================================================
-- STEP10: Internal Invariant Monitor TB (debug-signal driven)
--
-- Goals:
--   A) Prove internal stability:
--      - dbg_v_hat never contains U/X when the digit-select path matters
--      - dbg_v_hat equals v_to_vhat(dbg_v_term) (slice consistency)
--      - dbg_w_reg / dbg_w_next stay within a conservative safe bound
--      - dbg_init_mode is consistent with accepted-step count / ONLINE_DELAY_MUL
--      - dbg_p_raw is legal {-1,0,+1} when output is being produced
--
--   B) Add true signed-digit redundancy coverage:
--      - generate canonical SD streams (0/+1 or 0/-1)
--      - create redundant SD streams representing the SAME value by local rewrites:
--          (0, +1)  <->  (+1, -1)
--          (0, -1)  <->  (-1, +1)
--      - verify BOTH encodings meet the same numeric bound
--
-- Notes:
--   - A time-0 warning about v_hat U/X can occur before reset settles.
--     This TB only enforces "no unknowns" after reset has been released AND
--     once at least one accepted step has occurred.
-- ============================================================================

entity tb_step10_internal_invariants_strict is
end entity;

architecture tb of tb_step10_internal_invariants_strict is

  constant CLK_PERIOD : time := 10 ns;

  -- ================================================================
  -- Step10 CONFIG (fixed to match online multiplier contract)
  -- If you accept N_IN + DELTA steps, you will produce N_IN digits.
  -- ================================================================
  constant DELTA              : integer := ONLINE_DELAY_MUL; -- = 3
  constant N_IN_DIGITS_TB     : integer := 22;

  -- FIX: outputs must match input digit count when using feed+flush
  constant N_OUT_DIGITS_TB    : integer := N_IN_DIGITS_TB;

  -- FIX: accept exactly N_IN + DELTA steps (feed + flush)
  constant TOTAL_ACCEPT_STEPS : integer := N_IN_DIGITS_TB + DELTA;

  constant N_CASES             : integer := 250;   -- raise as needed
  constant MAX_CYCLES_PER_CASE : integer := 50000;

  -- FIX: FIFO must hold worst-case burst (add margin for stalls)
  constant FIFO_DEPTH          : integer := N_OUT_DIGITS_TB + 8;
  constant RECON_CA_BITS       : integer := 32;

  -- Conservative W bound (scaled integer units)
  -- w_fixed_t is 14-bit signed: range [-8192..8191] when W_FRAC_BITS=12
  -- Expected online residual should never need to exceed ~2.0 in magnitude.
  constant W_ABS_BOUND_S       : integer := (2 * W_SCALE) - 1; -- 8191

  --------------------------------------------------------------------
  -- Clock / reset
  --------------------------------------------------------------------
  signal clk   : std_logic := '0';
  signal rst_n : std_logic := '0';

  --------------------------------------------------------------------
  -- Core I/O
  --------------------------------------------------------------------
  signal core_ce    : std_logic := '1';
  signal in_valid   : std_logic := '0';
  signal x_digit_in : sd_digit_t := SD_ZERO;
  signal y_digit_in : sd_digit_t := SD_ZERO;

  signal p_digit_out : sd_digit_t := SD_ZERO;
  signal out_valid   : std_logic := '0';

  -- Debug taps
  signal dbg_w_reg     : w_fixed_t;
  signal dbg_w_next    : w_fixed_t;
  signal dbg_h1_term   : w_fixed_t;
  signal dbg_v_term    : v_fixed_t;
  signal dbg_v_hat     : v_hat_t;
  signal dbg_p_raw     : sd_digit_t;
  signal dbg_init_mode : std_logic;

  --------------------------------------------------------------------
  -- FIFO
  --------------------------------------------------------------------
  type fifo_mem_t is array (0 to FIFO_DEPTH-1) of sd_digit_t;
  signal fifo_mem   : fifo_mem_t := (others => SD_ZERO);
  signal fifo_wr    : integer range 0 to FIFO_DEPTH-1 := 0;
  signal fifo_rd    : integer range 0 to FIFO_DEPTH-1 := 0;
  signal fifo_count : integer range 0 to FIFO_DEPTH   := 0;

  signal fifo_dout  : sd_digit_t := SD_ZERO;

  --------------------------------------------------------------------
  -- Recon (OTFC)
  --------------------------------------------------------------------
  signal recon_ce     : std_logic := '1';
  signal recon_start  : std_logic := '0';
  signal recon_in_vld : std_logic := '0';
  signal recon_d_in   : sd_digit_t := SD_ZERO;

  signal recon_w      : w_fixed_t := (others => '0');
  signal recon_vld    : std_logic := '0';
  signal recon_cnt    : integer range 0 to N_OUT_DIGITS_TB := 0;

  --------------------------------------------------------------------
  -- Authoritative counters (tracked by monitor)
  --------------------------------------------------------------------
  signal acc_steps_s : integer range 0 to TOTAL_ACCEPT_STEPS := 0;
  signal in_idx_s    : integer range 0 to N_IN_DIGITS_TB     := 0;
  signal started_s   : std_logic := '0'; -- becomes '1' after first accepted step post-reset

  --------------------------------------------------------------------
  -- Digit vector types
  --------------------------------------------------------------------
  type digit_vec_t is array (0 to N_IN_DIGITS_TB-1) of sd_digit_t;

  --------------------------------------------------------------------
  -- Helpers
  --------------------------------------------------------------------
  function iabs(x : integer) return integer is
  begin
    if x < 0 then return -x; else return x; end if;
  end function;

  function has_unknown_slv(v : std_logic_vector) return boolean is
    variable i : integer;
    variable c : std_logic;
  begin
    for i in v'range loop
      c := v(i);
      if (c /= '0') and (c /= '1') then
        return true;
      end if;
    end loop;
    return false;
  end function;

  function has_unknown_signed(v : signed) return boolean is
  begin
    return has_unknown_slv(std_logic_vector(v));
  end function;

  function has_unknown_sd(v : sd_digit_t) return boolean is
  begin
    return has_unknown_slv(std_logic_vector(v));
  end function;

  function pow2(e : integer) return integer is
    variable r : integer := 1;
    variable k : integer;
  begin
    if e <= 0 then
      return 1;
    end if;
    for k in 1 to e loop
      r := r * 2;
    end loop;
    return r;
  end function;

  function tail_bound_lsb(L : integer) return integer is
    variable e : integer;
  begin
    e := W_FRAC_BITS - L;
    if e <= 0 then
      return 2;
    else
      return pow2(e) + 2;
    end if;
  end function;

begin

  -- ================================================================
  -- Sanity checks (simulation-time, VHDL-2008 safe)
  -- ================================================================
  -- synthesis translate_off
  assert N_OUT_DIGITS_TB = N_IN_DIGITS_TB
    report "TB config error: N_OUT must equal N_IN when using TOTAL_ACCEPT_STEPS = N_IN + DELTA"
    severity failure;

  assert FIFO_DEPTH >= N_OUT_DIGITS_TB
    report "TB config error: FIFO_DEPTH must be >= N_OUT_DIGITS_TB"
    severity failure;
  -- synthesis translate_on

  --------------------------------------------------------------------
  -- Clock
  --------------------------------------------------------------------
  clk <= not clk after CLK_PERIOD/2;

  --------------------------------------------------------------------
  -- DUT core (LOCKED CLEAN VERSION)
  --------------------------------------------------------------------
  dut_core : entity work.new_msdf_core_seq_r2_dbg_clean
    port map (
      clk         => clk,
      rst_n       => rst_n,
      ce          => core_ce,
      x_digit_in  => x_digit_in,
      y_digit_in  => y_digit_in,
      in_valid    => in_valid,
      p_digit_out => p_digit_out,
      out_valid   => out_valid,

      dbg_w_reg     => dbg_w_reg,
      dbg_w_next    => dbg_w_next,
      dbg_h1_term   => dbg_h1_term,
      dbg_v_term    => dbg_v_term,
      dbg_v_hat     => dbg_v_hat,
      dbg_p_raw     => dbg_p_raw,
      dbg_init_mode => dbg_init_mode
    );

  --------------------------------------------------------------------
  -- Recon
  --------------------------------------------------------------------
  u_recon : entity work.msdf_mul_otfc_recon_r2
    generic map (
      CA_BITS    => RECON_CA_BITS,
      MAX_DIGITS => N_OUT_DIGITS_TB
    )
    port map (
      clk         => clk,
      rst_n       => rst_n,
      ce          => recon_ce,
      start       => recon_start,
      in_valid    => recon_in_vld,
      d_in        => recon_d_in,
      recon_out   => recon_w,
      out_valid   => recon_vld,
      digit_count => recon_cnt
    );

  --------------------------------------------------------------------
  -- FIFO head (combinational)
  --------------------------------------------------------------------
  fifo_dout <= fifo_mem(fifo_rd) when fifo_count > 0 else SD_ZERO;
  recon_d_in   <= fifo_dout;
  recon_in_vld <= '1' when (recon_ce = '1' and fifo_count > 0) else '0';

  --------------------------------------------------------------------
  -- Monitor: strict contract + FIFO integrity + accepted-step counting
  -- (single source of truth, like Step9)
  --------------------------------------------------------------------
  fifo_mon : process
    type sd_log_t is array (0 to N_OUT_DIGITS_TB-1) of sd_digit_t;
    variable push_log : sd_log_t;

    variable push_count_v : integer := 0;
    variable pop_count_v  : integer := 0;

    variable do_push  : boolean;
    variable do_pop   : boolean;

    variable count_next : integer;
    variable rd_next    : integer;
    variable wr_next    : integer;

    variable popped     : sd_digit_t;

    variable step_taken : boolean;
    variable post_init  : boolean;
    variable acc_old    : integer;
  begin
    wait until rising_edge(clk);

    -- allow delta settle
    wait for 0 ns;
    wait for 0 ns;

    if rst_n = '0' then
      assert out_valid = '0'
        report "TB FAIL: out_valid asserted during reset"
        severity failure;
    end if;

    if (rst_n = '0') or (recon_start = '1') then
      fifo_mem    <= (others => SD_ZERO);
      fifo_wr     <= 0;
      fifo_rd     <= 0;
      fifo_count  <= 0;

      acc_steps_s <= 0;
      in_idx_s    <= 0;
      started_s   <= '0';

      push_count_v := 0;
      pop_count_v  := 0;

    else
      step_taken := (core_ce = '1') and (in_valid = '1');
      acc_old    := acc_steps_s;

      post_init := (acc_old >= DELTA);

      -- core output validity rules
      if out_valid = '1' then
        assert step_taken
          report "TB FAIL: out_valid=1 but no accepted step (ce/in_valid not both 1)"
          severity failure;

        assert post_init
          report "TB FAIL: out_valid=1 during init phase (acc_old=" & integer'image(acc_old) & ")"
          severity failure;

        assert is_valid_sd_digit(p_digit_out)
          report "TB FAIL: illegal p_digit_out when out_valid=1"
          severity failure;
      end if;

      if step_taken and post_init then
        assert out_valid = '1'
          report "TB FAIL: missing out_valid on post-init accepted step (acc_old=" & integer'image(acc_old) & ")"
          severity failure;
      end if;

      if step_taken then
        started_s <= '1';

        if acc_steps_s < TOTAL_ACCEPT_STEPS then
          acc_steps_s <= acc_steps_s + 1;
        end if;

        if in_idx_s < N_IN_DIGITS_TB then
          in_idx_s <= in_idx_s + 1;
        end if;
      end if;

      -- FIFO pop when recon can accept and data is present
      do_pop  := (recon_ce = '1') and (fifo_count > 0);
      -- FIFO push when core produces a digit
      do_push := (out_valid = '1');

      count_next := fifo_count;
      rd_next    := fifo_rd;
      wr_next    := fifo_wr;

      if do_pop then
        popped := fifo_mem(rd_next);

        assert pop_count_v < push_count_v
          report "TB FAIL: popped before corresponding push (drop/dup/reorder)"
          severity failure;

        assert popped = push_log(pop_count_v)
          report "TB FAIL: drop/dup/reorder detected at index " & integer'image(pop_count_v)
          severity failure;

        pop_count_v := pop_count_v + 1;

        rd_next := rd_next + 1;
        if rd_next = FIFO_DEPTH then rd_next := 0; end if;

        count_next := count_next - 1;
      end if;

      if do_push then
        assert count_next < FIFO_DEPTH
          report "TB FAIL: FIFO overflow (push happened when full)"
          severity failure;

        assert push_count_v < N_OUT_DIGITS_TB
          report "TB FAIL: core produced too many digits"
          severity failure;

        fifo_mem(wr_next) <= p_digit_out;

        push_log(push_count_v) := p_digit_out;
        push_count_v := push_count_v + 1;

        wr_next := wr_next + 1;
        if wr_next = FIFO_DEPTH then wr_next := 0; end if;

        count_next := count_next + 1;
      end if;

      fifo_rd    <= rd_next;
      fifo_wr    <= wr_next;
      fifo_count <= count_next;
    end if;
  end process;

  --------------------------------------------------------------------
  -- Debug invariants monitor (THIS IS THE STEP10 VALUE)
  --------------------------------------------------------------------
  dbg_mon : process
    variable vh_scaled : integer;
    variable wr_i      : integer;
    variable wn_i      : integer;
    variable acc_now   : integer;
    variable exp_init  : std_logic;
  begin
    wait until rising_edge(clk);
    wait for 0 ns;
    wait for 0 ns;

    if rst_n = '0' then
      null;
    else
      -- Only enforce strict "no unknowns" once we have actually started stepping
      if started_s = '1' then

        -- dbg_init_mode must match accepted-step count (post-settle)
        acc_now := acc_steps_s;
        if acc_now < ONLINE_DELAY_MUL then
          exp_init := '1';
        else
          exp_init := '0';
        end if;

        assert dbg_init_mode = exp_init
          report "TB FAIL: dbg_init_mode mismatch: acc_steps=" & integer'image(acc_now) &
                 " dbg_init_mode=" & std_logic'image(dbg_init_mode) &
                 " expected=" & std_logic'image(exp_init)
          severity failure;

        -- If a step is being accepted this cycle, digit-select path matters NOW.
        if (core_ce = '1') and (in_valid = '1') then

          -- v_hat must not contain U/X
          assert (not has_unknown_signed(dbg_v_hat))
            report "TB FAIL: dbg_v_hat contains U/X during accepted step"
            severity failure;

          -- v_term should also be clean when we use it for v_hat consistency
          assert (not has_unknown_signed(dbg_v_term))
            report "TB FAIL: dbg_v_term contains U/X during accepted step"
            severity failure;

          -- v_hat must be consistent with v_to_vhat slice
          assert dbg_v_hat = v_to_vhat(dbg_v_term)
            report "TB FAIL: dbg_v_hat != v_to_vhat(dbg_v_term) during accepted step"
            severity failure;

          -- v_hat scaled integer must be in representable range [-8..7] (and clean)
          vh_scaled := vhat_to_scaled_int(dbg_v_hat);
          assert (vh_scaled >= -8) and (vh_scaled <= 7)
            report "TB FAIL: dbg_v_hat out of range: " & integer'image(vh_scaled)
            severity failure;

          -- w bounds (only if clean)
          assert (not has_unknown_signed(dbg_w_reg))
            report "TB FAIL: dbg_w_reg contains U/X during accepted step"
            severity failure;

          assert (not has_unknown_signed(dbg_w_next))
            report "TB FAIL: dbg_w_next contains U/X during accepted step"
            severity failure;

          wr_i := to_integer(dbg_w_reg);
          wn_i := to_integer(dbg_w_next);

          assert iabs(wr_i) <= W_ABS_BOUND_S
            report "TB FAIL: dbg_w_reg exceeded bound: " & integer'image(wr_i)
            severity failure;

          assert iabs(wn_i) <= W_ABS_BOUND_S
            report "TB FAIL: dbg_w_next exceeded bound: " & integer'image(wn_i)
            severity failure;

          -- p_raw must be a legal sd digit when we are in post-init mode
          if dbg_init_mode = '0' then
            assert (not has_unknown_sd(dbg_p_raw))
              report "TB FAIL: dbg_p_raw contains U/X during accepted post-init step"
              severity failure;

            assert is_valid_sd_digit(dbg_p_raw)
              report "TB FAIL: dbg_p_raw illegal value during accepted post-init step"
              severity failure;
          end if;

        end if; -- accepted step

        -- When out_valid is asserted, output digit must be legal AND clean
        if out_valid = '1' then
          assert (not has_unknown_sd(p_digit_out))
            report "TB FAIL: p_digit_out contains U/X when out_valid=1"
            severity failure;

          assert is_valid_sd_digit(p_digit_out)
            report "TB FAIL: p_digit_out illegal when out_valid=1"
            severity failure;

          -- Also enforce that init_mode is off in any cycle where we claim output valid
          assert dbg_init_mode = '0'
            report "TB FAIL: out_valid=1 while dbg_init_mode=1 (should be post-init only)"
            severity failure;
        end if;

      end if; -- started_s

    end if; -- rst
  end process;

  --------------------------------------------------------------------
  -- Stimulus: random cases + redundancy (canonical vs redundant encodings)
  --------------------------------------------------------------------
  stim : process
    variable seed : integer := 12345;

    function next_seed(s : integer) return integer is
      variable t : integer;
    begin
      t := (s * 17 + 5) mod 65521;
      if t < 0 then t := -t; end if;
      return t;
    end function;

    procedure rand_frac_scaled(variable s : inout integer; variable v : out integer) is
      variable r : integer;
    begin
      s := next_seed(s);
      r := s mod (2*W_SCALE - 1);
      v := r - (W_SCALE - 1);
    end procedure;

    function abs_i(x : integer) return integer is
    begin
      if x < 0 then return -x; else return x; end if;
    end function;

    function ref_mul_fixed(xv : integer; yv : integer) return integer is
    begin
      return (xv * yv) / W_SCALE;
    end function;

    function frac_sd_digit(x_i : integer; digit_idx : integer) return sd_digit_t is
      variable mag    : integer;
      variable bitpos : integer;
      variable b      : integer;
      variable d      : sd_digit_t;
    begin
      if (digit_idx < 0) or (digit_idx >= N_IN_DIGITS_TB) then
        return SD_ZERO;
      end if;

      if x_i < 0 then mag := -x_i; else mag := x_i; end if;

      bitpos := (W_FRAC_BITS - 1) - digit_idx;
      if bitpos < 0 then
        b := 0;
      else
        b := (mag / pow2(bitpos)) mod 2;
      end if;

      if b = 1 then d := SD_POS1; else d := SD_ZERO; end if;

      if x_i < 0 then
        if d = SD_POS1 then return SD_NEG1; else return SD_ZERO; end if;
      else
        return d;
      end if;
    end function;

    procedure build_canonical_stream(val_scaled : integer; variable d : out digit_vec_t) is
      variable i : integer;
    begin
      for i in 0 to N_IN_DIGITS_TB-1 loop
        d(i) := frac_sd_digit(val_scaled, i);
      end loop;
    end procedure;

    -- Create a redundant SD stream representing the SAME value via local rewrite:
    --   (0, +1) -> (+1, -1)
    --   (0, -1) -> (-1, +1)
    procedure make_redundant(variable s : inout integer; variable d : inout digit_vec_t) is
      variable i : integer;
      variable r : integer;
    begin
      for i in 0 to N_IN_DIGITS_TB-2 loop
        s := next_seed(s);
        r := s mod 10; -- 0..9
        if r < 2 then  -- ~20% chance apply rewrite when pattern matches
          if (d(i) = SD_ZERO) and (d(i+1) = SD_POS1) then
            d(i)   := SD_POS1;
            d(i+1) := SD_NEG1;
          elsif (d(i) = SD_ZERO) and (d(i+1) = SD_NEG1) then
            d(i)   := SD_NEG1;
            d(i+1) := SD_POS1;
          end if;
        end if;
      end loop;
    end procedure;

    procedure tick_fall is
    begin
      wait until falling_edge(clk);
      wait for 0 ns;
    end procedure;

    procedure tick_rise is
    begin
      wait until rising_edge(clk);
      wait for 1 ns;
    end procedure;

    procedure do_reset is
    begin
      tick_fall;
      rst_n      <= '0';
      core_ce    <= '1';
      in_valid   <= '0';
      x_digit_in <= SD_ZERO;
      y_digit_in <= SD_ZERO;
      recon_ce   <= '1';
      recon_start <= '0';

      tick_rise;
      tick_rise;

      tick_fall;
      rst_n <= '1';
      tick_rise;
    end procedure;

    procedure pulse_recon_start is
    begin
      tick_fall;
      recon_start <= '1';
      tick_rise;
      tick_fall;
      recon_start <= '0';
      tick_rise;
    end procedure;

    procedure run_one(label_s : string; xv : integer; yv : integer; xstream : digit_vec_t; ystream : digit_vec_t; variable s : inout integer) is
      variable cyc       : integer;
      variable ref_i     : integer;
      variable out_i     : integer;
      variable bnd_final : integer;

      variable core_burst0  : integer := 0;
      variable recon_burst0 : integer := 0;

      variable core_pat  : std_logic;
      variable recon_pat : std_logic;

      variable want_step  : boolean;
      variable will_push  : boolean;
      variable will_pop   : boolean;
      variable fifo_after : integer;
      variable safe_core  : std_logic;

      variable idx_now : integer;
      variable r10     : integer;
    begin
      ref_i     := ref_mul_fixed(xv, yv);
      bnd_final := tail_bound_lsb(N_OUT_DIGITS_TB);

      cyc := 0;

      do_reset;
      pulse_recon_start;

      while recon_cnt < N_OUT_DIGITS_TB loop

        -- heavy-ish stall patterns (lighter than Step9, still meaningful)
        -- core bursts off
        if core_burst0 > 0 then
          core_pat    := '0';
          core_burst0 := core_burst0 - 1;
        else
          s := next_seed(s);
          if (s mod 80) < 8 then
            core_burst0 := 4 + (s mod 10); -- 4..13 cycles off
            core_pat    := '0';
          else
            s := next_seed(s);
            r10 := s mod 10;
            if r10 < 7 then core_pat := '1'; else core_pat := '0'; end if;
          end if;
        end if;

        -- recon bursts off (creates FIFO pressure)
        if recon_burst0 > 0 then
          recon_pat    := '0';
          recon_burst0 := recon_burst0 - 1;
        else
          s := next_seed(s);
          if (s mod 100) < 10 then
            recon_burst0 := 6 + (s mod 14); -- 6..19 cycles off
            recon_pat    := '0';
          else
            s := next_seed(s);
            r10 := s mod 10;
            if r10 < 6 then recon_pat := '1'; else recon_pat := '0'; end if;
          end if;
        end if;

        -- safe backpressure (don’t allow true overflow)
        want_step := (acc_steps_s < TOTAL_ACCEPT_STEPS);

        will_push := (want_step and (core_pat = '1') and (acc_steps_s >= DELTA));
        will_pop  := ((recon_pat = '1') and (fifo_count > 0));

        fifo_after := fifo_count;
        if will_pop  then fifo_after := fifo_after - 1; end if;
        if will_push then fifo_after := fifo_after + 1; end if;

        if fifo_after <= FIFO_DEPTH then
          safe_core := core_pat;
        else
          safe_core := '0';
        end if;

        -- drive pins on falling edge
        tick_fall;

        idx_now := in_idx_s;

        if idx_now < N_IN_DIGITS_TB then
          x_digit_in <= xstream(idx_now);
          y_digit_in <= ystream(idx_now);
        else
          x_digit_in <= SD_ZERO;
          y_digit_in <= SD_ZERO;
        end if;

        core_ce  <= safe_core;
        recon_ce <= recon_pat;

        if (safe_core = '1') and want_step then
          in_valid <= '1';
        else
          in_valid <= '0';
        end if;

        tick_rise;

        cyc := cyc + 1;
        if cyc > MAX_CYCLES_PER_CASE then
          assert false
            report "TB FAIL: watchdog (" & label_s & ") recon_cnt=" & integer'image(recon_cnt) &
                   " fifo_count=" & integer'image(fifo_count) &
                   " acc_steps=" & integer'image(acc_steps_s)
            severity failure;
        end if;

      end loop;

      out_i := to_integer(recon_w);

      assert acc_steps_s = TOTAL_ACCEPT_STEPS
        report "TB FAIL: acc_steps != expected (" & label_s & ") acc_steps=" &
               integer'image(acc_steps_s) & " expected=" & integer'image(TOTAL_ACCEPT_STEPS)
        severity failure;

      assert abs_i(out_i - ref_i) <= bnd_final
        report "TB FAIL: value mismatch (" & label_s & ") out=" & integer'image(out_i) &
               " ref=" & integer'image(ref_i) &
               " bound=" & integer'image(bnd_final)
        severity failure;

      report "PASS: " & label_s &
             " out=" & integer'image(out_i) &
             " ref=" & integer'image(ref_i) &
             " bound=" & integer'image(bnd_final) &
             " acc_steps=" & integer'image(acc_steps_s)
        severity note;
    end procedure;

    variable t  : integer;
    variable xv : integer;
    variable yv : integer;

    variable x_can : digit_vec_t;
    variable y_can : digit_vec_t;
    variable x_red : digit_vec_t;
    variable y_red : digit_vec_t;

  begin
    report "========================================" severity note;
    report "STEP10 INTERNAL INVARIANTS + SD REDUNDANCY START" severity note;
    report "N_CASES=" & integer'image(N_CASES) &
           " N_IN=" & integer'image(N_IN_DIGITS_TB) &
           " N_OUT=" & integer'image(N_OUT_DIGITS_TB) &
           " FIFO_DEPTH=" & integer'image(FIFO_DEPTH) severity note;
    report "========================================" severity note;

    recon_ce <= '1';
    core_ce  <= '1';

    t := 0;
    while t < N_CASES loop
      rand_frac_scaled(seed, xv);
      rand_frac_scaled(seed, yv);

      if (xv = 0) and (yv = 0) then
        xv := W_SCALE/2;
        yv := W_SCALE/4;
      end if;

      -- build canonical
      build_canonical_stream(xv, x_can);
      build_canonical_stream(yv, y_can);

      -- redundant variants (same numeric value)
      x_red := x_can;
      y_red := y_can;
      make_redundant(seed, x_red);
      make_redundant(seed, y_red);

      run_one("STEP10_T" & integer'image(t) & "_CAN", xv, yv, x_can, y_can, seed);
      run_one("STEP10_T" & integer'image(t) & "_RED", xv, yv, x_red, y_red, seed);

      if (t > 0) and ((t mod 25) = 0) then
        report "  progress: case=" & integer'image(t) severity note;
      end if;

      t := t + 1;
    end loop;

    report "TB PASSED: STEP10 internal invariants + SD redundancy OK" severity note;
    wait;
  end process;

end architecture;
