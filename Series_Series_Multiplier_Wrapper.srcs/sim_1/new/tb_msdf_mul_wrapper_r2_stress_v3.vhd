-- ============================================================
-- TB: tb_msdf_mul_wrapper_r2_stress_v3
--
-- Purpose
--   Stress-certification testbench for the top-level wrapper `msdf_mul_wrapper_r2`.
--   This is intended as a “lock it” regression before importing the wrapper into a
--   MAC project.
--
-- DUT context
--   Wrapper integrates:
--   . sfix_to_msdf2_stream_r2 (X/Y digit generators, IN = OUT + δ)
--   . sd_digit_fifo_r2 for X, Y, and P digit buffering (P FIFO supports push-on-full if pop same cycle)
--   . new_msdf_core_seq_r2_dbg_clean (radix-2 online multiplier core, δ = ONLINE_DELAY_MUL)
--   . msdf_mul_otfc_recon_r2 (push-side reconstruction, OUT digits)
--   . ready/busy control + protection against start while busy
--
-- What this TB validates
--   Protocol and completion
--   . Waits for ready before starting each op
--   . Ensures p_valid is low in IDLE before start (clean idle)
--   . Busy asserts shortly after start
--   . Operation completion is defined as: ready='1' AND p_valid='0'  (stream drained)
--
--   Output stream correctness under backpressure
--   . Drives p_ready with multiple adverse patterns (including long stalls)
--   . Counts accepted digits correctly using a local VARIABLE `pr`:
--       accept_now := (p_valid='1') AND (pr='1')
--     This avoids the classic VHDL delta-cycle pitfall of sampling the p_ready SIGNAL.
--   . Requires exactly OUT_DIGITS accepted digits per operation (no drop/dup/missing)
--
--   Numeric correctness
--   . Captures prod_out when prod_valid pulses
--   . Compares against fixed-point reference (clamped inputs), tolerance BOUND_C LSBs
--
-- Stress structure
--   TEST 1
--   . 1000 back-to-back operations with PAT_RANDOM p_ready
--   TEST 2
--   . Directed + 50 random ops each for hard p_ready patterns:
--       HOLD_LOW_50_THEN_HIGH, BURSTY_7LOW_3HIGH, ALTERNATING
--
-- Notes and known limitations (by design)
--   . ce is held at '1' (no clock-enable stalls here)
--   . This TB does not re-prove internal core invariants (covered by Step10/Step11 TBs)
--   . This TB treats prod_valid as “final push-side result became available”; it does not
--     require it to coincide with stream drain (wrapper drains before ready returns).
--
-- Expected outcome
--   . For every operation: accepted digits = OUT_DIGITS_C
--   . prod_valid observed at least once
--   . |prod_out - ref| <= BOUND_C
--   . No timeouts across all patterns
-- ============================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

entity tb_msdf_mul_wrapper_r2_stress_v3 is
end entity;

architecture tb of tb_msdf_mul_wrapper_r2_stress_v3 is

  constant CLK_PERIOD   : time    := 10 ns;

  constant OUT_DIGITS_C : integer := 24;
  constant FIFO_DEPTH_C : integer := 32;
  constant CA_BITS_C    : integer := 28;

  constant BOUND_C      : integer := 2;

  constant NUM_STRESS_OPS_C   : integer := 1000;
  constant NUM_STALL_CASES_C  : integer := 50;

  constant CYCLE_LIMIT_C : integer := 1200000;

  signal clk   : std_logic := '0';
  signal rst_n : std_logic := '0';
  signal ce    : std_logic := '1';

  signal start : std_logic := '0';
  signal ready : std_logic;
  signal busy  : std_logic;

  signal x_in  : w_fixed_t := W_ZERO;
  signal y_in  : w_fixed_t := W_ZERO;

  signal p_digit : sd_digit_t;
  signal p_valid : std_logic;
  signal p_ready : std_logic := '1';

  signal prod_out   : w_fixed_t;
  signal prod_valid : std_logic;

  signal dbg_w_reg     : w_fixed_t;
  signal dbg_w_next    : w_fixed_t;
  signal dbg_h1_term   : w_fixed_t;
  signal dbg_v_term    : v_fixed_t;
  signal dbg_v_hat     : v_hat_t;
  signal dbg_p_raw     : sd_digit_t;
  signal dbg_init_mode : std_logic;

  signal err_start_while_busy : std_logic;

begin

  clk <= not clk after CLK_PERIOD/2;

  uut : entity work.msdf_mul_wrapper_r2
    generic map (
      OUT_DIGITS_G    => OUT_DIGITS_C,
      FIFO_DEPTH_G    => FIFO_DEPTH_C,
      RECON_CA_BITS_G => CA_BITS_C
    )
    port map (
      clk   => clk,
      rst_n => rst_n,
      ce    => ce,

      start => start,
      x_in  => x_in,
      y_in  => y_in,

      ready => ready,
      busy  => busy,

      p_digit => p_digit,
      p_valid => p_valid,
      p_ready => p_ready,

      prod_out   => prod_out,
      prod_valid => prod_valid,

      dbg_w_reg     => dbg_w_reg,
      dbg_w_next    => dbg_w_next,
      dbg_h1_term   => dbg_h1_term,
      dbg_v_term    => dbg_v_term,
      dbg_v_hat     => dbg_v_hat,
      dbg_p_raw     => dbg_p_raw,
      dbg_init_mode => dbg_init_mode,

      err_start_while_busy => err_start_while_busy
    );

  stim : process
    variable seed : integer := 1234567;

    function next_seed(s : integer) return integer is
      variable t : integer;
    begin
      t := (s * 1103515245 + 12345) mod 2147483647;
      if t < 0 then t := -t; end if;
      return t;
    end function;

    function abs_i(v : integer) return integer is
    begin
      if v < 0 then return -v; else return v; end if;
    end function;

    function clamp_int(v : integer) return integer is
      constant ONE_I : integer := 2**W_FRAC_BITS;
      constant LO_I  : integer := -ONE_I + 1;
      constant HI_I  : integer :=  ONE_I - 1;
    begin
      if v < LO_I then return LO_I;
      elsif v > HI_I then return HI_I;
      else return v;
      end if;
    end function;

    function seed_to_wfixed(s : integer) return w_fixed_t is
      constant ONE_I : integer := 2**W_FRAC_BITS;
      constant LIM   : integer := ONE_I - 64;
      variable r     : integer;
      variable v     : integer;
    begin
      r := s mod (2*LIM);
      v := r - LIM;
      return to_signed(v, W_TOTAL_BITS);
    end function;

    procedure tick is
    begin
      wait until rising_edge(clk);
      wait for 1 ns;
    end procedure;

    procedure reset_all is
    begin
      rst_n   <= '0';
      ce      <= '1';
      start   <= '0';
      x_in    <= W_ZERO;
      y_in    <= W_ZERO;
      p_ready <= '1';
      tick; tick;
      rst_n <= '1';
      tick;
    end procedure;

    type ready_pat_t is (PAT_RANDOM, PAT_HOLD_LOW_50_THEN_HIGH, PAT_BURSTY, PAT_ALTERNATING, PAT_ALWAYS1);

    function pat_name(p : ready_pat_t) return string is
    begin
      case p is
        when PAT_RANDOM                 => return "RANDOM";
        when PAT_HOLD_LOW_50_THEN_HIGH  => return "HOLD_LOW_50_THEN_HIGH";
        when PAT_BURSTY                 => return "BURSTY_7LOW_3HIGH";
        when PAT_ALTERNATING            => return "ALTERNATING";
        when others                     => return "ALWAYS1";
      end case;
    end function;

    -- IMPORTANT: returns pr (variable), then we drive p_ready <= pr.
    procedure drive_p_ready(pat : ready_pat_t; cyc : integer; variable pr : inout std_logic) is
      variable r    : integer;
      variable modv : integer;
    begin
      case pat is
        when PAT_ALWAYS1 =>
          pr := '1';

        when PAT_RANDOM =>
          seed := next_seed(seed);
          r := seed mod 10;
          if r <= 2 then pr := '0'; else pr := '1'; end if;

        when PAT_HOLD_LOW_50_THEN_HIGH =>
          if cyc < 50 then pr := '0'; else pr := '1'; end if;

        when PAT_BURSTY =>
          modv := cyc mod 10;
          if modv <= 6 then pr := '0'; else pr := '1'; end if;

        when PAT_ALTERNATING =>
          if (cyc mod 2) = 0 then pr := '0'; else pr := '1'; end if;
      end case;

      p_ready <= pr;
    end procedure;

    procedure start_op(xv : w_fixed_t; yv : w_fixed_t) is
    begin
      while ready /= '1' loop
        tick;
      end loop;

      -- clean idle
      for k in 1 to 3 loop
        tick;
      end loop;
      assert p_valid = '0'
        report "WRAP TB ERROR: p_valid not low in IDLE before start."
        severity failure;

      x_in  <= xv;
      y_in  <= yv;

      start <= '1';
      tick;
      start <= '0';
    end procedure;

    procedure run_one_op(
      xv : w_fixed_t;
      yv : w_fixed_t;
      pat : ready_pat_t;
      constant label_s : in string
    ) is
      variable cycles     : integer := 0;
      variable cyc_idx    : integer := 0;

      variable pr         : std_logic := '1';
      variable accept_now : boolean;

      variable p_acc_cnt  : integer := 0;

      variable prod_seen  : boolean := false;
      variable out_i      : integer := 0;

      variable x_ci   : integer;
      variable y_ci   : integer;
      variable ref_i  : integer;
      variable diff_i : integer;

      constant ONE_I : integer := 2**W_FRAC_BITS;

      variable last_prod_valid : std_logic := '0';
    begin
      p_acc_cnt := 0;
      prod_seen := false;
      pr := '1';
      p_ready <= pr;

      start_op(xv, yv);

      -- busy should assert soon
      for k in 1 to 80 loop
        tick;
        exit when busy = '1';
      end loop;
      assert busy = '1'
        report "WRAP TB ERROR: busy did not assert after start in " & label_s
        severity failure;

      -- Run until (ready=1 and stream empty). Count accepts correctly with pr.
      loop
        exit when (ready = '1') and (p_valid = '0');

        cycles := cycles + 1;
        if cycles > CYCLE_LIMIT_C then
          report "WRAP TB TIMEOUT " & label_s &
                 " pat=" & pat_name(pat) &
                 " p_acc=" & integer'image(p_acc_cnt) &
                 " p_valid=" & std_logic'image(p_valid) &
                 " pr=" & std_logic'image(pr) &
                 " busy=" & std_logic'image(busy) &
                 " ready=" & std_logic'image(ready) &
                 " prod_seen=" & boolean'image(prod_seen) &
                 " err=" & std_logic'image(err_start_while_busy)
            severity error;
          assert false report "WRAP TB ERROR: timeout in " & label_s severity failure;
        end if;

        drive_p_ready(pat, cyc_idx, pr);

        -- Decide acceptance for THIS rising edge using pr (not p_ready signal)
        accept_now := (p_valid = '1') and (pr = '1');

        tick;

        if accept_now then
          p_acc_cnt := p_acc_cnt + 1;
        end if;

        -- Optional sanity: err flag should never rise in normal single-start flow
        assert err_start_while_busy = '0'
          report "WRAP TB ERROR: err_start_while_busy asserted unexpectedly in " & label_s
          severity failure;

        -- prod_valid should be a pulse (wrapper drives prod_valid_r as 1-cycle)
        assert not ((last_prod_valid = '1') and (prod_valid = '1'))
          report "WRAP TB ERROR: prod_valid stuck high (expected pulse) in " & label_s
          severity failure;
        last_prod_valid := prod_valid;

        if prod_valid = '1' then
          prod_seen := true;
          out_i := to_integer(prod_out);
        end if;

        assert p_acc_cnt <= OUT_DIGITS_C
          report "WRAP TB ERROR: accepted > OUT_DIGITS in " & label_s &
                 " pat=" & pat_name(pat) &
                 " p_acc_cnt=" & integer'image(p_acc_cnt)
          severity failure;

        cyc_idx := cyc_idx + 1;
      end loop;

      assert prod_seen
        report "WRAP TB ERROR: finished but prod_valid never seen in " & label_s &
               " pat=" & pat_name(pat)
        severity failure;

      assert p_acc_cnt = OUT_DIGITS_C
        report "WRAP TB ERROR: wrong digit count in " & label_s &
               " pat=" & pat_name(pat) &
               " expected=" & integer'image(OUT_DIGITS_C) &
               " got=" & integer'image(p_acc_cnt)
        severity failure;

      -- Numeric check
      x_ci  := clamp_int(to_integer(xv));
      y_ci  := clamp_int(to_integer(yv));
      ref_i := (x_ci * y_ci) / ONE_I;

      diff_i := abs_i(out_i - ref_i);

      assert diff_i <= BOUND_C
        report "WRAP TB ERROR: numeric mismatch " & label_s &
               " pat=" & pat_name(pat) &
               " out=" & integer'image(out_i) &
               " ref=" & integer'image(ref_i) &
               " diff=" & integer'image(diff_i) &
               " bound=" & integer'image(BOUND_C)
        severity failure;

      report "PASS WRAP OP: " & label_s &
             " pat=" & pat_name(pat) &
             " digits=" & integer'image(p_acc_cnt) &
             " out=" & integer'image(out_i) &
             " ref=" & integer'image(ref_i) &
             " diff=" & integer'image(diff_i)
        severity note;
    end procedure;

    procedure test_back_to_back_stress is
      variable xv_v : w_fixed_t;
      variable yv_v : w_fixed_t;
    begin
      report "========================================" severity note;
      report "TEST 1: BACK-TO-BACK STRESS (1000 ops)" severity note;
      report "p_ready pattern: RANDOM" severity note;
      report "========================================" severity note;

      for i in 1 to NUM_STRESS_OPS_C loop
        seed := next_seed(seed);
        xv_v := seed_to_wfixed(seed);
        seed := next_seed(seed);
        yv_v := seed_to_wfixed(seed);

        run_one_op(xv_v, yv_v, PAT_RANDOM, "STRESS_" & integer'image(i));

        if (i mod 100) = 0 then
          report "Progress: completed " & integer'image(i) & " / " & integer'image(NUM_STRESS_OPS_C) severity note;
        end if;
      end loop;

      report "TEST 1 PASSED" severity note;
    end procedure;

    procedure test_hard_stall_patterns is
      variable xv_v : w_fixed_t;
      variable yv_v : w_fixed_t;

      procedure run_pattern(pat : ready_pat_t) is
      begin
        report "----------------------------------------" severity note;
        report "TEST 2 PATTERN: " & pat_name(pat) severity note;
        report "----------------------------------------" severity note;

        run_one_op(to_signed(0, W_TOTAL_BITS), to_signed(0, W_TOTAL_BITS), pat, "DIR_0x0_" & pat_name(pat));
        run_one_op(to_signed( 2**(W_FRAC_BITS-1), W_TOTAL_BITS),
                   to_signed( 2**(W_FRAC_BITS-1), W_TOTAL_BITS), pat, "DIR_0p5x0p5_" & pat_name(pat));
        run_one_op(to_signed(-2**(W_FRAC_BITS-1), W_TOTAL_BITS),
                   to_signed( 2**(W_FRAC_BITS-1), W_TOTAL_BITS), pat, "DIR_-0p5x0p5_" & pat_name(pat));

        for k in 1 to NUM_STALL_CASES_C loop
          seed := next_seed(seed);
          xv_v := seed_to_wfixed(seed);
          seed := next_seed(seed);
          yv_v := seed_to_wfixed(seed);

          run_one_op(xv_v, yv_v, pat, "STALL_" & pat_name(pat) & "_" & integer'image(k));
        end loop;

        report "PATTERN PASSED: " & pat_name(pat) severity note;
      end procedure;

    begin
      report "========================================" severity note;
      report "TEST 2: HARD p_ready PATTERNS" severity note;
      report "========================================" severity note;

      run_pattern(PAT_HOLD_LOW_50_THEN_HIGH);
      run_pattern(PAT_BURSTY);
      run_pattern(PAT_ALTERNATING);

      report "TEST 2 PASSED" severity note;
    end procedure;

  begin
    report "========================================" severity note;
    report "WRAPPER STRESS TB START (v3)" severity note;
    report "OUT_DIGITS=" & integer'image(OUT_DIGITS_C) &
           " FIFO_DEPTH=" & integer'image(FIFO_DEPTH_C) &
           " CA_BITS=" & integer'image(CA_BITS_C)
      severity note;
    report "========================================" severity note;

    reset_all;

    run_one_op(to_signed(0, W_TOTAL_BITS), to_signed(0, W_TOTAL_BITS), PAT_ALWAYS1, "SANITY_0x0");
    run_one_op(to_signed( 2**(W_FRAC_BITS-1), W_TOTAL_BITS),
               to_signed( 2**(W_FRAC_BITS-1), W_TOTAL_BITS), PAT_ALWAYS1, "SANITY_0p5x0p5");

    test_back_to_back_stress;
    test_hard_stall_patterns;

    report "========================================" severity note;
    report "ALL STRESS TESTS PASSED: wrapper can be locked." severity note;
    report "========================================" severity note;

    wait;
  end process;

end architecture;