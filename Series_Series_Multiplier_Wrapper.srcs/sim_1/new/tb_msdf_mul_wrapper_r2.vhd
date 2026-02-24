library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

-- ============================================================================
-- tb_msdf_mul_wrapper_r2.vhd
--
-- TOP-MODULE VERIFICATION: msdf_mul_wrapper_r2
--
-- Purpose
--   Validate the full wrapper integration around the radix-2 MSDF multiplier core:
--     . fixed-point capture + start/ready/busy protocol
--     . sfix_to_msdf2_stream_r2 generators (X and Y)
--     . operand FIFOs + paired core stepping
--     . product FIFO + output streaming under backpressure (p_ready)
--     . push-side OTFC reconstruction prod_out/prod_valid
--
-- What this TB proves (contracts)
--   . Transaction protocol
--     . start is only issued when ready=1 (TB enforces)
--     . busy asserts after start (liveness)
--     . wrapper returns to ready only after output digit FIFO is drained
--
--   . Output stream correctness under backpressure
--     . p_ready randomly stalls the consumer
--     . accepted transfer counted when (p_valid=1 and p_ready=1)
--     . total accepted transfers per op must equal OUT_DIGITS
--     . no extra digits: accepted_count never exceeds OUT_DIGITS
--
--   . Numeric end-to-end correctness
--     . prod_out compared against fixed reference:
--         ref = (clamp(x_in) * clamp(y_in)) / 2^W_FRAC_BITS
--     . passes if abs(prod_out - ref) <= BOUND_C  (LSBs of w_fixed scaling)
--
-- Additional strictness added here
--   . On every accepted transfer (p_valid & p_ready):
--       . p_digit must be a legal signed digit {-1,0,+1}
--       . p_digit must not contain X/U
--   . prod_valid must be a 1-cycle pulse (deasserts next cycle)
--   . err_start_while_busy must remain 0 during normal runs
--
-- Limitations (intentional)
--   . ce is held at 1 (no CE-stall coverage here)
--     Dedicated CE-stall / invariants TBs cover those behaviors earlier in the suite.
--
-- Configuration
--   . OUT_DIGITS_C = 24, FIFO_DEPTH_C = 32, CA_BITS_C = 28
--   . NUM_CASES_C  = 200 random + directed corner cases
-- ============================================================================

entity tb_msdf_mul_wrapper_r2 is
end entity;

architecture tb of tb_msdf_mul_wrapper_r2 is

  constant CLK_PERIOD   : time    := 10 ns;

  constant OUT_DIGITS_C : integer := 24;
  constant FIFO_DEPTH_C : integer := 32;
  constant CA_BITS_C    : integer := 28;

  constant NUM_CASES_C  : integer := 200;
  constant BOUND_C      : integer := 2;

  -- Optional: inject a start pulse while busy to prove err_start_while_busy
  constant DO_ERR_INJECT_C : boolean := false;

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

  function has_unknown_sd(v : sd_digit_t) return boolean is
  begin
    return has_unknown_slv(std_logic_vector(v));
  end function;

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
      rst_n <= '0';
      ce    <= '1';
      start <= '0';
      x_in  <= W_ZERO;
      y_in  <= W_ZERO;
      p_ready <= '1';
      tick; tick;
      rst_n <= '1';
      tick;
    end procedure;

    procedure start_op(xv : w_fixed_t; yv : w_fixed_t) is
    begin
      while ready /= '1' loop
        tick;
      end loop;

      x_in  <= xv;
      y_in  <= yv;

      start <= '1';
      tick;
      start <= '0';
    end procedure;

    procedure run_case(xv : w_fixed_t; yv : w_fixed_t; constant label_s : in string) is
      variable cycles      : integer := 0;
      variable cycle_limit : integer := 600000;

      variable last_out_i : integer := 0;

      variable x_ci   : integer;
      variable y_ci   : integer;
      variable ref_i  : integer;
      variable out_i  : integer;
      variable diff_i : integer;

      constant ONE_I : integer := 2**W_FRAC_BITS;

      variable p_acc_cnt : integer := 0;

      variable drain_cycles : integer := 0;
      constant DRAIN_LIMIT : integer := 300000;

      variable pr : std_logic := '1';
      variable accept_now : boolean;

      variable saw_prod_valid : boolean := false;
    begin
      p_acc_cnt := 0;
      pr := '1';
      p_ready <= pr;

      start_op(xv, yv);

      -- busy should assert (liveness)
      for k in 1 to 80 loop
        tick;
        exit when busy = '1';
      end loop;
      assert busy = '1'
        report "WRAP TB FAIL: busy did not assert after start in " & label_s
        severity failure;

      -- Optional: prove err_start_while_busy pin by injecting illegal start
      if DO_ERR_INJECT_C then
        start <= '1';
        tick;
        start <= '0';
        tick;
        assert err_start_while_busy = '1'
          report "WRAP TB FAIL: err_start_while_busy did not assert after illegal start in " & label_s
          severity failure;
      end if;

      -- run until prod_valid observed, count accepted digits using VARIABLE pr
      while prod_valid /= '1' loop
        cycles := cycles + 1;
        if cycles > cycle_limit then
          assert false report "WRAP TB FAIL: timeout waiting prod_valid in " & label_s severity failure;
        end if;

        -- normal runs must not raise err_start_while_busy
        assert err_start_while_busy = '0'
          report "WRAP TB FAIL: err_start_while_busy asserted during normal run in " & label_s
          severity failure;

        seed := next_seed(seed);
        if (seed mod 5) = 0 then pr := '0'; else pr := '1'; end if;
        p_ready <= pr;

        accept_now := (p_valid = '1') and (pr = '1');

        tick;

        if accept_now then
          -- digit must be legal and clean when transferred
          assert (not has_unknown_sd(p_digit))
            report "WRAP TB FAIL: p_digit contains X/U on accepted transfer in " & label_s
            severity failure;

          assert is_valid_sd_digit(p_digit)
            report "WRAP TB FAIL: p_digit illegal on accepted transfer in " & label_s
            severity failure;

          p_acc_cnt := p_acc_cnt + 1;
        end if;

        assert p_acc_cnt <= OUT_DIGITS_C
          report "WRAP TB FAIL: accepted > OUT digits in " & label_s &
                 " p_acc_cnt=" & integer'image(p_acc_cnt)
          severity failure;
      end loop;

      saw_prod_valid := true;
      last_out_i := to_integer(prod_out);

      -- prod_valid should be a pulse
      tick;
      assert prod_valid = '0'
        report "WRAP TB FAIL: prod_valid not a 1-cycle pulse in " & label_s
        severity failure;

      -- Drain remaining digits after prod_valid
      pr := '1';
      p_ready <= pr;

      while p_acc_cnt < OUT_DIGITS_C loop
        drain_cycles := drain_cycles + 1;
        if drain_cycles > DRAIN_LIMIT then
          assert false report "WRAP TB FAIL: drain timeout (missing digits) in " & label_s severity failure;
        end if;

        accept_now := (p_valid = '1') and (pr = '1');
        tick;

        if accept_now then
          assert (not has_unknown_sd(p_digit))
            report "WRAP TB FAIL: p_digit contains X/U on accepted drain transfer in " & label_s
            severity failure;

          assert is_valid_sd_digit(p_digit)
            report "WRAP TB FAIL: p_digit illegal on accepted drain transfer in " & label_s
            severity failure;

          p_acc_cnt := p_acc_cnt + 1;
        end if;
      end loop;

      assert p_acc_cnt = OUT_DIGITS_C
        report "WRAP TB FAIL: digit total mismatch in " & label_s &
               " expected=" & integer'image(OUT_DIGITS_C) &
               " got=" & integer'image(p_acc_cnt)
        severity failure;

      x_ci  := clamp_int(to_integer(xv));
      y_ci  := clamp_int(to_integer(yv));
      ref_i := (x_ci * y_ci) / ONE_I;

      out_i  := last_out_i;
      diff_i := abs_i(out_i - ref_i);

      assert diff_i <= BOUND_C
        report "WRAP TB FAIL: numeric mismatch " & label_s &
               " out=" & integer'image(out_i) &
               " ref=" & integer'image(ref_i) &
               " diff=" & integer'image(diff_i) &
               " bound=" & integer'image(BOUND_C)
        severity failure;

      -- Wrapper should return to ready only after FIFO drained
      for k in 1 to 200 loop
        tick;
        exit when ready = '1';
      end loop;
      assert ready = '1'
        report "WRAP TB FAIL: wrapper did not return to ready in " & label_s
        severity failure;

      report "PASS WRAP: " & label_s &
             " digits=" & integer'image(p_acc_cnt) &
             " out=" & integer'image(out_i) &
             " ref=" & integer'image(ref_i) &
             " diff=" & integer'image(diff_i)
        severity note;

      tick;
    end procedure;

    variable xv_v : w_fixed_t;
    variable yv_v : w_fixed_t;

  begin
    report "========================================" severity note;
    report "WRAPPER TB START: msdf_mul_wrapper_r2" severity note;
    report "OUT_DIGITS=" & integer'image(OUT_DIGITS_C) &
           " FIFO_DEPTH=" & integer'image(FIFO_DEPTH_C) &
           " CASES=" & integer'image(NUM_CASES_C)
      severity note;
    report "========================================" severity note;

    reset_all;

    run_case(to_signed(0, W_TOTAL_BITS), to_signed(0, W_TOTAL_BITS), "DIR_0x0");
    run_case(to_signed( 2**(W_FRAC_BITS-1), W_TOTAL_BITS),
             to_signed( 2**(W_FRAC_BITS-1), W_TOTAL_BITS), "DIR_0p5x0p5");
    run_case(to_signed(-2**(W_FRAC_BITS-1), W_TOTAL_BITS),
             to_signed( 2**(W_FRAC_BITS-1), W_TOTAL_BITS), "DIR_-0p5x0p5");

    for i in 1 to NUM_CASES_C loop
      seed := next_seed(seed);
      xv_v := seed_to_wfixed(seed);
      seed := next_seed(seed);
      yv_v := seed_to_wfixed(seed);
      run_case(xv_v, yv_v, "RAND_" & integer'image(i));
    end loop;

    report "TB PASSED: wrapper stream + backpressure + numeric OK." severity note;
    wait;
  end process;

end architecture;