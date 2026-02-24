-- ============================================================================
-- tb_step6_regression_random_strict_v3
--
-- Purpose
--   Step-6 randomized regression for the updated online MSDF radix-2 core
--   (new_msdf_core_seq_r2_dbg_clean) integrated with:
--     core -> FIFO -> OTFC reconstruction (msdf_mul_otfc_recon_r2)
--
-- Key contracts assumed
--   - A core step is "accepted" only when (core_ce='1' and in_valid='1')
--   - Online delay is DELTA_TB = ONLINE_DELAY_MUL (δ)
--   - Total accepted steps per case must be: N_IN_DIGITS_TB + δ
--
-- What this TB verifies
--   1) Strict digit-stream integrity through FIFO (no drop/dup/reorder)
--      - Logs every pushed p_digit_out from the core
--      - On every pop to recon, asserts popped digit matches the logged digit
--
--   2) Prefix correctness of reconstruction (streaming correctness)
--      - TB independently accumulates the popped digit prefix value
--      - On each pop, asserts recon_out tracks the same prefix within a tight bound
--
--   3) Final numeric correctness after N_OUT_DIGITS_TB output digits
--      - |recon_out - reference(x*y)| <= tail_bound_lsb(N_OUT_DIGITS_TB)
--
--   4) Robustness under stalls
--      Each test case runs in one of four modes (selected by i mod 4):
--        - NO_STALL, CORE_STALL, RECON_STALL, BOTH_STALL
--      Core and recon enables are independently randomized (~70% asserted).
--
-- Notes
--   - A time-0 warning about v_hat containing U/X can occur before reset settles.
--     All checks are applied after reset and after recon_start re-initialization.
--   - FIFO_DEPTH is chosen >= N_OUT_DIGITS_TB, so Step6 focuses on correctness
--     (digit integrity + recon correctness) rather than buffer overflow behavior.
-- ============================================================================



library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

entity tb_step6_regression_random_strict_v3 is
end entity;

architecture tb of tb_step6_regression_random_strict_v3 is

  constant CLK_PERIOD : time := 10 ns;

  -- ====== CONFIG ======
  constant N_IN_DIGITS_TB      : integer := 16;
  constant N_OUT_DIGITS_TB     : integer := 16;
  constant DELTA_TB            : integer := ONLINE_DELAY_MUL;
  constant TOTAL_ACCEPT_STEPS  : integer := N_IN_DIGITS_TB + DELTA_TB;

  constant N_CASES_PER_SEED    : integer := 500;
  constant N_SEEDS             : integer := 3;
  constant MAX_CYCLES_PER_CASE : integer := 200000;

  -- IMPORTANT: deep enough to hold ALL output digits of a case.
  -- This makes Step6 about correctness, not about buffer sizing.
  constant FIFO_DEPTH          : integer := N_OUT_DIGITS_TB + 4;

  constant RECON_CA_BITS       : integer := 28;

  -- ====== CLOCK/RESET ======
  signal clk   : std_logic := '0';
  signal rst_n : std_logic := '0';

  -- ====== CORE ======
  signal core_ce    : std_logic := '1';
  signal in_valid   : std_logic := '0';
  signal x_digit_in : sd_digit_t := SD_ZERO;
  signal y_digit_in : sd_digit_t := SD_ZERO;

  signal p_digit_out : sd_digit_t := SD_ZERO;
  signal out_valid   : std_logic := '0';

  -- ====== FIFO ======
  type fifo_mem_t is array (0 to FIFO_DEPTH-1) of sd_digit_t;
  signal fifo_mem   : fifo_mem_t := (others => SD_ZERO);
  signal fifo_wr    : integer range 0 to FIFO_DEPTH-1 := 0;
  signal fifo_rd    : integer range 0 to FIFO_DEPTH-1 := 0;
  signal fifo_count : integer range 0 to FIFO_DEPTH := 0;

  signal fifo_dout  : sd_digit_t := SD_ZERO;

  -- ====== RECON ======
  signal recon_ce     : std_logic := '1';
  signal recon_start  : std_logic := '0';
  signal recon_in_vld : std_logic := '0';
  signal recon_d_in   : sd_digit_t := SD_ZERO;

  signal recon_w   : w_fixed_t := (others => '0');
  signal recon_vld : std_logic := '0';
  signal recon_cnt : integer range 0 to N_OUT_DIGITS_TB := 0;

begin

  clk <= not clk after CLK_PERIOD/2;

  ---------------------------------------------------------------------------
  -- DUT core
  ---------------------------------------------------------------------------
  dut_core : entity work.new_msdf_core_seq_r2_dbg_clean
    port map (
      clk         => clk,
      rst_n       => rst_n,
      ce          => core_ce,
      x_digit_in  => x_digit_in,
      y_digit_in  => y_digit_in,
      in_valid    => in_valid,
      p_digit_out => p_digit_out,
      out_valid   => out_valid
    );

  ---------------------------------------------------------------------------
  -- Recon
  ---------------------------------------------------------------------------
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

  ---------------------------------------------------------------------------
  -- FIFO head (combinational)
  ---------------------------------------------------------------------------
  fifo_dout <= fifo_mem(fifo_rd) when fifo_count > 0 else SD_ZERO;

  recon_d_in   <= fifo_dout;
  recon_in_vld <= '1' when (recon_ce = '1' and fifo_count > 0) else '0';

  ---------------------------------------------------------------------------
  -- FIFO with strict no-drop/no-dup checks (single coherent count update)
  ---------------------------------------------------------------------------
  fifo_proc : process(clk)
    type sd_log_t is array (natural range <>) of sd_digit_t;
    variable push_log : sd_log_t(0 to N_OUT_DIGITS_TB-1);

    variable push_count_v : integer := 0;
    variable pop_count_v  : integer := 0;

    variable do_push : boolean;
    variable do_pop  : boolean;

    variable count_next : integer;
    variable rd_next    : integer;
    variable wr_next    : integer;

    variable popped : sd_digit_t;
  begin
    if rising_edge(clk) then
      if (rst_n = '0') or (recon_start = '1') then
        fifo_mem   <= (others => SD_ZERO);
        fifo_wr    <= 0;
        fifo_rd    <= 0;
        fifo_count <= 0;

        push_count_v := 0;
        pop_count_v  := 0;
      else
        do_pop  := (recon_ce = '1') and (fifo_count > 0);
        do_push := (out_valid = '1');

        count_next := fifo_count;
        rd_next    := fifo_rd;
        wr_next    := fifo_wr;

        -- POP
        if do_pop then
          popped := fifo_mem(rd_next);

          assert pop_count_v < push_count_v
            report "TB FAIL: popped before corresponding push (drop/dup/ordering bug)"
            severity failure;

          assert popped = push_log(pop_count_v)
            report "TB FAIL: drop/dup/reorder detected at index " & integer'image(pop_count_v)
            severity failure;

          pop_count_v := pop_count_v + 1;

          rd_next := rd_next + 1;
          if rd_next = FIFO_DEPTH then rd_next := 0; end if;

          count_next := count_next - 1;
        end if;

        -- PUSH
        if do_push then
          assert count_next < FIFO_DEPTH
            report "TB FAIL: FIFO overflow (should be impossible with FIFO_DEPTH >= N_OUT_DIGITS)"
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

        if recon_cnt = N_OUT_DIGITS_TB then
          assert push_count_v = N_OUT_DIGITS_TB
            report "TB FAIL: push_count != N_OUT at end push_count=" & integer'image(push_count_v)
            severity failure;

          assert pop_count_v = N_OUT_DIGITS_TB
            report "TB FAIL: pop_count != N_OUT at end pop_count=" & integer'image(pop_count_v)
            severity failure;
        end if;

      end if;
    end if;
  end process;

  ---------------------------------------------------------------------------
  -- Stimulus + strict prefix bound + final bound
  ---------------------------------------------------------------------------
  stim : process
    type mode_t is (NO_STALL, CORE_STALL, RECON_STALL, BOTH_STALL);

    variable seed_base : integer := 12345;
    variable seed      : integer := 0;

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

    function tail_bound_lsb(L : integer) return integer is
      variable e : integer;
    begin
      e := W_FRAC_BITS - L;
      if e <= 0 then
        return 2;
      else
        return (2**e) + 2;
      end if;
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
        b := (mag / (2**bitpos)) mod 2;
      end if;

      if b = 1 then d := SD_POS1; else d := SD_ZERO; end if;

      if x_i < 0 then
        if d = SD_POS1 then return SD_NEG1; else return SD_ZERO; end if;
      else
        return d;
      end if;
    end function;

    procedure prefix_accum(
      variable acc  : inout integer;
      constant d    : in sd_digit_t;
      constant k    : in integer
    ) is
      variable di : integer;
      variable w  : integer;
    begin
      if k <= 0 then return; end if;
      di := sd_to_integer(d);
      w  := W_SCALE / (2**k);
      acc := acc + (di * w);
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
      rst_n       <= '0';
      core_ce     <= '1';
      in_valid    <= '0';
      x_digit_in  <= SD_ZERO;
      y_digit_in  <= SD_ZERO;
      recon_start <= '0';
      recon_ce    <= '1';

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

    procedure run_one_case(label_s : string; xv : integer; yv : integer; m : mode_t; variable s : inout integer) is
      variable cyc       : integer;
      variable acc_steps : integer;
      variable in_idx    : integer;

      variable ref_i     : integer;
      variable out_i     : integer;
      variable bnd_final : integer;

      variable tb_prefix    : integer;
      variable k_out        : integer;
      variable bound_prefix : integer;

      variable core_pat  : std_logic;
      variable recon_pat : std_logic;

      variable core_ce_n  : std_logic;
      variable recon_ce_n : std_logic;

      variable want_step  : boolean;
      variable actual_step : boolean;

      variable will_pop    : boolean;
      variable pop_dig_pre : sd_digit_t;
    begin
      ref_i := ref_mul_fixed(xv, yv);
      bnd_final := tail_bound_lsb(N_OUT_DIGITS_TB);

      cyc := 0;
      acc_steps := 0;
      in_idx := 0;

      tb_prefix := 0;
      k_out := 0;

      do_reset;
      pulse_recon_start;

      while recon_cnt < N_OUT_DIGITS_TB loop

        case m is
          when NO_STALL =>
            core_pat  := '1';
            recon_pat := '1';

          when CORE_STALL =>
            s := next_seed(s);
            if (s mod 10) < 7 then core_pat := '1'; else core_pat := '0'; end if;
            recon_pat := '1';

          when RECON_STALL =>
            core_pat := '1';
            s := next_seed(s);
            if (s mod 10) < 7 then recon_pat := '1'; else recon_pat := '0'; end if;

          when BOTH_STALL =>
            s := next_seed(s);
            if (s mod 10) < 7 then core_pat := '1'; else core_pat := '0'; end if;
            s := next_seed(s);
            if (s mod 10) < 7 then recon_pat := '1'; else recon_pat := '0'; end if;
        end case;

        recon_ce_n := recon_pat;

        -- We still keep "polite" backpressure, but overflow cannot occur now anyway.
        if fifo_count = FIFO_DEPTH then
          core_ce_n := '0';
        else
          core_ce_n := core_pat;
        end if;

        want_step := (core_ce_n = '1') and (acc_steps < TOTAL_ACCEPT_STEPS);

        tick_fall;

        if in_idx < N_IN_DIGITS_TB then
          x_digit_in <= frac_sd_digit(xv, in_idx);
          y_digit_in <= frac_sd_digit(yv, in_idx);
        else
          x_digit_in <= SD_ZERO;
          y_digit_in <= SD_ZERO;
        end if;

        core_ce  <= core_ce_n;
        recon_ce <= recon_ce_n;

        if want_step then
          in_valid <= '1';
        else
          in_valid <= '0';
        end if;

        will_pop := (recon_ce_n = '1') and (fifo_count > 0);
        if will_pop then
          pop_dig_pre := fifo_dout;
        else
          pop_dig_pre := SD_ZERO;
        end if;

        tick_rise;

        actual_step := (core_ce = '1') and (in_valid = '1');
        if actual_step then
          acc_steps := acc_steps + 1;
          if in_idx < N_IN_DIGITS_TB then
            in_idx := in_idx + 1;
          end if;
        end if;

        if will_pop then
          k_out := k_out + 1;
          prefix_accum(tb_prefix, pop_dig_pre, k_out);

          bound_prefix := (W_SCALE / (2**k_out)) + 2;

          assert abs_i(to_integer(recon_w) - tb_prefix) <= bound_prefix
            report "TB FAIL: prefix mismatch (" & label_s & ") k=" & integer'image(k_out) &
                   " dut_prefix=" & integer'image(to_integer(recon_w)) &
                   " tb_prefix=" & integer'image(tb_prefix) &
                   " bound=" & integer'image(bound_prefix)
            severity failure;
        end if;

        cyc := cyc + 1;
        if cyc > MAX_CYCLES_PER_CASE then
          assert false
            report "TB FAIL: watchdog (" & label_s & ") recon_cnt=" & integer'image(recon_cnt) &
                   " fifo_count=" & integer'image(fifo_count) &
                   " acc_steps=" & integer'image(acc_steps)
            severity failure;
        end if;

      end loop;

      out_i := to_integer(recon_w);

      assert acc_steps = TOTAL_ACCEPT_STEPS
        report "TB FAIL: acc_steps != expected (" & label_s & ") acc_steps=" &
               integer'image(acc_steps) & " expected=" & integer'image(TOTAL_ACCEPT_STEPS)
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
             " acc_steps=" & integer'image(acc_steps)
        severity note;

    end procedure;

    procedure run_seed_suite(seed_id : integer) is
      variable i  : integer;
      variable xv : integer;
      variable yv : integer;
      variable m  : mode_t;
    begin
      report "========================================" severity note;
      report "STEP6 v3 RANDOM REGRESSION seed_id=" & integer'image(seed_id) severity note;
      report "cases=" & integer'image(N_CASES_PER_SEED) & " (mix modes by i mod 4)" severity note;
      report "FIFO_DEPTH=" & integer'image(FIFO_DEPTH) & " (>= N_OUT_DIGITS, no overflow)" severity note;
      report "========================================" severity note;

      i := 0;
      while i < N_CASES_PER_SEED loop
        rand_frac_scaled(seed, xv);
        rand_frac_scaled(seed, yv);

        if (xv = 0) and (yv = 0) then
          xv := W_SCALE/2;
          yv := W_SCALE/4;
        end if;

        case (i mod 4) is
          when 0 => m := NO_STALL;
          when 1 => m := CORE_STALL;
          when 2 => m := RECON_STALL;
          when others => m := BOTH_STALL;
        end case;

        run_one_case("STEP6V3_S" & integer'image(seed_id) & "_T" & integer'image(i), xv, yv, m, seed);

        if (i > 0) and ((i mod 100) = 0) then
          report "  progress: seed_id=" & integer'image(seed_id) & " case=" & integer'image(i)
            severity note;
        end if;

        i := i + 1;
      end loop;
    end procedure;

    variable sidx : integer;
  begin
    recon_ce <= '1';
    core_ce  <= '1';

    sidx := 0;
    while sidx < N_SEEDS loop
      seed := seed_base + (101 * sidx);
      run_seed_suite(sidx);
      sidx := sidx + 1;
    end loop;

    report "TB PASSED: STEP6 v3 randomized regression (strict digit integrity + prefix bound + final bound) OK"
      severity note;
    wait;
  end process;

end architecture;
