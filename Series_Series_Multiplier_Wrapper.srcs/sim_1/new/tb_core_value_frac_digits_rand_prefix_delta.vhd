-- ============================================================================
-- Testbench 5: Prefix + Final Value + ONLINE DELAY (δ) Timing Law
--
-- Goal
--   Combine three things in one TB:
--   (1) numeric correctness (final reconstructed value vs fixed-point reference),
--   (2) “prefix behaves like a stream” sanity (recon prefix evolves consistently),
--   (3) strict δ timing law for the core under CE stalls:
--         - no out_valid before δ accepted steps
--         - after that, out_pulses = acc_steps - δ
--
-- What it checks
--   A) Final value:
--      |recon_w - ref_mul_fixed(x,y)| <= tail_bound_lsb(N_OUT)
--
--   B) δ timing law (core-level):
--      When out_valid='1':
--        acc_steps > δ
--        out_pulses = acc_steps - δ
--      This is the key “online delay” contract, validated even with random CE stalls.
--
--   C) Prefix sanity (TB-side reconstruction vs recon_w):
--      Maintain a TB-side prefix accumulator from the digits that recon consumes,
--      then require recon_w to track it within a loose safe bound.
--
-- Notes
--   - PRNG is Vivado-safe: seed is updated only via procedures (inout seed).
--   - A time-0 v_hat U/X warning may appear before reset; post-reset behavior is
--     what this TB validates.
-- ============================================================================


library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

entity tb_core_value_frac_digits_rand_prefix_delta is
end entity;

architecture tb of tb_core_value_frac_digits_rand_prefix_delta is

  constant CLK_PERIOD : time := 10 ns;

  constant N_IN_DIGITS_TB  : integer := 16;
  constant N_OUT_DIGITS_TB : integer := 16;
  constant DELTA_TB        : integer := ONLINE_DELAY_MUL; -- expected 3

  -- feed N_IN digits, then δ flush accepted steps with zeros
  constant TOTAL_ACCEPT_STEPS : integer := N_IN_DIGITS_TB + DELTA_TB;

  constant MAX_CYCLES    : integer := 600000;
  constant N_RAND_TESTS  : integer := 50;

  signal clk   : std_logic := '0';
  signal rst_n : std_logic := '0';

  -- core CE can stall, recon CE runs free
  signal core_ce  : std_logic := '1';
  signal recon_ce : std_logic := '1';

  signal in_valid : std_logic := '0';

  signal x_digit_in  : sd_digit_t := SD_ZERO;
  signal y_digit_in  : sd_digit_t := SD_ZERO;

  signal p_digit_out : sd_digit_t := SD_ZERO;
  signal out_valid   : std_logic := '0';

  -- FIFO1 between core and recon
  signal p_buf_vld    : std_logic := '0';
  signal p_buf_dig    : sd_digit_t := SD_ZERO;
  signal recon_accept : std_logic := '0';

  -- recon
  signal start_recon : std_logic := '0';
  signal recon_w     : w_fixed_t := (others => '0');
  signal recon_vld   : std_logic := '0';
  signal recon_cnt   : integer range 0 to N_OUT_DIGITS_TB := 0;

begin

  clk <= not clk after CLK_PERIOD/2;

  ---------------------------------------------------------------------------
  -- DUT
  ---------------------------------------------------------------------------
  dut : entity work.new_msdf_core_seq_r2_dbg_clean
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
  -- FIFO1: POP then PUSH (push wins)
  ---------------------------------------------------------------------------
  process(clk)
  begin
    if rising_edge(clk) then
      if (rst_n = '0') or (start_recon = '1') then
        p_buf_vld <= '0';
        p_buf_dig <= SD_ZERO;
      else
        -- POP (recon consumes buffered digit)
        if (recon_ce = '1') and (p_buf_vld = '1') then
          p_buf_vld <= '0';
        end if;

        -- PUSH (capture core output pulse)
        if out_valid = '1' then
          p_buf_vld <= '1';
          p_buf_dig <= p_digit_out;
        end if;
      end if;
    end if;
  end process;

  recon_accept <= '1' when (recon_ce = '1' and p_buf_vld = '1') else '0';

  ---------------------------------------------------------------------------
  -- Recon (free-running CE)
  ---------------------------------------------------------------------------
  u_recon : entity work.msdf_mul_otfc_recon_r2
    generic map (
      CA_BITS    => 28,
      MAX_DIGITS => N_OUT_DIGITS_TB
    )
    port map (
      clk         => clk,
      rst_n       => rst_n,
      ce          => recon_ce,
      start       => start_recon,
      in_valid    => recon_accept,
      d_in        => p_buf_dig,
      recon_out   => recon_w,
      out_valid   => recon_vld,
      digit_count => recon_cnt
    );

  ---------------------------------------------------------------------------
  -- Stimulus + Checks
  ---------------------------------------------------------------------------
  stim : process
    type mode_t is (NO_STALL, RAND_CE_STALL);

    -- PRNG seed (Vivado-safe)
    variable seed_sv : integer := 19;

    -------------------------------------------------------------------------
    -- Pure helper: OK in Vivado
    -------------------------------------------------------------------------
    function next_seed(s : integer) return integer is
    begin
      return (s * 17 + 5) mod 65521;
    end function;

    function abs_i(x : integer) return integer is
    begin
      if x < 0 then return -x; else return x; end if;
    end function;

    function ref_mul_fixed(xv : integer; yv : integer) return integer is
    begin
      -- xv and yv already scaled by W_SCALE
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

    -------------------------------------------------------------------------
    -- Vivado-safe PRNG procedures (seed is inout)
    -------------------------------------------------------------------------
    procedure prng_step(variable seed : inout integer) is
    begin
      seed := next_seed(seed);
    end procedure;

    procedure prng_rand_frac_scaled(
      variable seed : inout integer;
      variable v    : out   integer
    ) is
      variable r : integer;
    begin
      prng_step(seed);
      r := seed mod (2*W_SCALE - 1);  -- 0..2*W_SCALE-2
      v := r - (W_SCALE - 1);         -- -(W_SCALE-1)..+(W_SCALE-1)
    end procedure;

    procedure prng_rand_ce70(
      variable seed : inout integer;
      variable ce_o : out   std_logic
    ) is
    begin
      prng_step(seed);
      if (seed mod 10) < 7 then
        ce_o := '1';
      else
        ce_o := '0';
      end if;
    end procedure;

    -------------------------------------------------------------------------
    -- Fractional MSDF digit generator for numbers in [-1,1)
    -------------------------------------------------------------------------
    function frac_sd_digit(x_i : integer; digit_idx : integer) return sd_digit_t is
      variable mag    : integer;
      variable bitpos : integer;
      variable b      : integer;
      variable d      : sd_digit_t;
    begin
      if (digit_idx < 0) or (digit_idx >= N_IN_DIGITS_TB) then
        return SD_ZERO;
      end if;

      if x_i < 0 then
        mag := -x_i;
      else
        mag := x_i;
      end if;

      bitpos := (W_FRAC_BITS - 1) - digit_idx;
      if bitpos < 0 then
        b := 0;
      else
        b := (mag / (2**bitpos)) mod 2;
      end if;

      if b = 1 then
        d := SD_POS1;
      else
        d := SD_ZERO;
      end if;

      if x_i < 0 then
        if d = SD_POS1 then
          return SD_NEG1;
        else
          return SD_ZERO;
        end if;
      else
        return d;
      end if;
    end function;

    -------------------------------------------------------------------------
    -- TB-side per-digit prefix recon (2^-1,2^-2,... in W_SCALE units)
    -------------------------------------------------------------------------
    procedure prefix_accum(
      variable acc  : inout integer;
      constant d    : in sd_digit_t;
      constant k    : in integer
    ) is
      variable di : integer;
      variable w  : integer;
    begin
      if k <= 0 then
        return;
      end if;

      di := to_integer(d);

      -- NOTE:
      -- recon_w has only W_FRAC_BITS fractional bits, so for k > W_FRAC_BITS,
      -- weight becomes 0 in integer math. That's fine (those digits are below LSB).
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
      start_recon <= '0';

      tick_rise;
      tick_rise;

      tick_fall;
      rst_n <= '1';
      tick_rise;
    end procedure;

    procedure pulse_recon_start is
    begin
      tick_fall;
      start_recon <= '1';
      tick_rise;
      tick_fall;
      start_recon <= '0';
    end procedure;

    procedure run_case(label_s : string; xv : integer; yv : integer; m : mode_t) is
      variable cyc        : integer;
      variable acc_steps  : integer;
      variable in_idx     : integer;
      variable out_pulses : integer;

      variable x_i   : integer;
      variable y_i   : integer;
      variable ref_i : integer;
      variable out_i : integer;

      variable bnd_final : integer;

      variable core_ce_n : std_logic;
      variable want_step : boolean;

      variable k_out        : integer;
      variable tb_prefix    : integer;
      variable bound_prefix : integer;

      variable settled_cycles : integer;
    begin
      x_i := xv;
      y_i := yv;
      ref_i := ref_mul_fixed(x_i, y_i);

      cyc        := 0;
      acc_steps  := 0;
      in_idx     := 0;
      out_pulses := 0;

      k_out     := 0;
      tb_prefix := 0;

      do_reset;
      pulse_recon_start;

      bnd_final := tail_bound_lsb(N_OUT_DIGITS_TB);

      while recon_cnt < N_OUT_DIGITS_TB loop

        -- choose core_ce for next cycle
        if m = NO_STALL then
          core_ce_n := '1';
        else
          prng_rand_ce70(seed_sv, core_ce_n);
        end if;

        want_step := (core_ce_n = '1') and (acc_steps < TOTAL_ACCEPT_STEPS);

        -- inputs for next accepted step
        if in_idx < N_IN_DIGITS_TB then
          x_digit_in <= frac_sd_digit(x_i, in_idx);
          y_digit_in <= frac_sd_digit(y_i, in_idx);
        else
          x_digit_in <= SD_ZERO;
          y_digit_in <= SD_ZERO;
        end if;

        if want_step then
          in_valid <= '1';
        else
          in_valid <= '0';
        end if;

        core_ce <= core_ce_n;

        tick_rise;

        -- accepted step bookkeeping
        if (core_ce = '1') and (in_valid = '1') then
          acc_steps := acc_steps + 1;
          if in_idx < N_IN_DIGITS_TB then
            in_idx := in_idx + 1;
          end if;
        end if;

        -- out_valid bookkeeping + legality + DELTA TIMING LAW checks
        if out_valid = '1' then
          out_pulses := out_pulses + 1;

          assert is_valid_sd_digit(p_digit_out)
            report "TB FAIL: illegal p_digit_out when out_valid=1 (" & label_s & ")"
            severity failure;

          -- ONLINE DELAY (δ) CHECKS
          assert acc_steps > ONLINE_DELAY_MUL
            report "TB FAIL: out_valid before delta (" & label_s & ") acc_steps=" &
                   integer'image(acc_steps)
            severity failure;

          assert out_pulses = (acc_steps - ONLINE_DELAY_MUL)
            report "TB FAIL: delta timing mismatch (" & label_s & ") " &
                   "out_pulses=" & integer'image(out_pulses) &
                   " acc_steps=" & integer'image(acc_steps) &
                   " expected_out_pulses=" & integer'image(acc_steps - ONLINE_DELAY_MUL)
            severity failure;
        end if;

        -- prefix update ONLY when recon actually accepts a digit
        if recon_accept = '1' then
          k_out := k_out + 1;

          prefix_accum(tb_prefix, p_buf_dig, k_out);

          -- safe bound for remaining tail (loose-but-safe)
          bound_prefix := (W_SCALE / (2**k_out)) + 2;

          assert abs_i(to_integer(recon_w) - tb_prefix) <= bound_prefix
            report "TB FAIL: prefix mismatch (" & label_s & ") k=" & integer'image(k_out) &
                   " dut_prefix=" & integer'image(to_integer(recon_w)) &
                   " tb_prefix=" & integer'image(tb_prefix) &
                   " bound=" & integer'image(bound_prefix)
            severity failure;
        end if;

        -- watchdog
        cyc := cyc + 1;
        if cyc > MAX_CYCLES then
          assert false
            report "TB FAIL: watchdog (" & label_s & ") " &
                   "core_ce=" & std_logic'image(core_ce) &
                   " acc_steps=" & integer'image(acc_steps) &
                   " in_idx=" & integer'image(in_idx) &
                   " out_pulses=" & integer'image(out_pulses) &
                   " recon_cnt=" & integer'image(recon_cnt) &
                   " p_buf_vld=" & std_logic'image(p_buf_vld)
            severity failure;
        end if;

      end loop;

      settled_cycles := 0;
      while settled_cycles < 3 loop
        tick_rise;
        settled_cycles := settled_cycles + 1;
      end loop;

      out_i := to_integer(recon_w);

      if abs_i(out_i - ref_i) > bnd_final then
        assert false
          report "TB FAIL: value mismatch (" & label_s & ") out=" & integer'image(out_i) &
                 " ref=" & integer'image(ref_i) &
                 " bound=" & integer'image(bnd_final)
          severity failure;
      end if;

      assert out_pulses = N_OUT_DIGITS_TB
        report "TB FAIL: out_pulses mismatch (" & label_s & ") got=" & integer'image(out_pulses) &
               " exp=" & integer'image(N_OUT_DIGITS_TB)
        severity failure;

      assert k_out = N_OUT_DIGITS_TB
        report "TB FAIL: recon accepted digits mismatch (" & label_s & ") got=" & integer'image(k_out) &
               " exp=" & integer'image(N_OUT_DIGITS_TB)
        severity failure;

      report "PASS: " & label_s &
             " out=" & integer'image(out_i) &
             " ref=" & integer'image(ref_i) &
             " bound=" & integer'image(bnd_final) &
             " out_pulses=" & integer'image(out_pulses) &
             " recon_cnt=" & integer'image(recon_cnt)
        severity note;
    end procedure;

    procedure run_random_suite(m : mode_t; label_s : string) is
      variable i  : integer;
      variable xv : integer;
      variable yv : integer;
    begin
      report "========================================" severity note;
      report "RANDOM SUITE: " & label_s severity note;
      report "========================================" severity note;

      i := 0;
      while i < N_RAND_TESTS loop
        prng_rand_frac_scaled(seed_sv, xv);
        prng_rand_frac_scaled(seed_sv, yv);

        if (xv = 0) and (yv = 0) then
          xv := W_SCALE/2;
          yv := W_SCALE/4;
        end if;

        run_case(label_s & "_T" & integer'image(i), xv, yv, m);
        i := i + 1;
      end loop;
    end procedure;

  begin
    recon_ce <= '1';

    -- Directed sanity
    run_case("FRAC_NO_STALL_0p5x0p5",    (W_SCALE/2),      (W_SCALE/2),       NO_STALL);
    run_case("FRAC_NO_STALL_0p75x0p25",  (3*W_SCALE)/4,    (W_SCALE/4),       NO_STALL);
    run_case("FRAC_NO_STALL_-0p5x0p5",   -(W_SCALE/2),     (W_SCALE/2),       NO_STALL);
    run_case("FRAC_NO_STALL_0p9x-0p9",   (9*W_SCALE)/10,   -(9*W_SCALE)/10,   NO_STALL);

    -- Random suites
    run_random_suite(NO_STALL,      "RAND_NO_STALL");
    run_random_suite(RAND_CE_STALL, "RAND_CE_STALL");

    report "TB PASSED: per-digit prefix checks + delta timing checks + final checks OK"
      severity note;
    wait;
  end process;

end architecture;
