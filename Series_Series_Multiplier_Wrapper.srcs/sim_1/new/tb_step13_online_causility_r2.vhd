-- ============================================================
-- Step 13 (VHDL) : Online-causality proof TB for radix-2 MSDF multiplier
--
-- Property tested (radix-2 online multiplication with delay δ):
--   If two runs A and B have identical first (j + δ) ACCEPTED input digits
--   for both x and y, then the first j OUTPUT digits must be identical,
--   even if inputs diverge after that.
--
-- This TB instantiates TWO copies of the same multiplier core.
-- Both cores share the same (ce, in_valid) stall pattern.
-- Digits are driven directly (no generators/FIFOs), so "ACCEPTED digits"
-- means cycles where (ce='1' and in_valid='1').
--
-- Fix vs previous version:
--   Removed integer XOR (illegal). Seed mixing is done via unsigned(30 downto 0) XOR,
--   then converted back to integer safely (always < 2^31).
-- ============================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;
use work.msdf_mul_pkg_r2_tb.all;  -- to_sd_digit / sd_to_integer

entity tb_step13_online_causality_r2 is
end entity;

architecture tb of tb_step13_online_causality_r2 is

  constant CLK_PERIOD   : time    := 10 ns;

  constant OUT_DIGITS_C : integer := 24;
  constant IN_DIGITS_C  : integer := OUT_DIGITS_C + ONLINE_DELAY_MUL;  -- OUT + δ

  constant NUM_CASES_C  : integer := 200;

  signal clk   : std_logic := '0';
  signal rst_n : std_logic := '0';
  signal ce    : std_logic := '1';

  -- Shared input handshake (both cores see the same accept pattern)
  signal in_valid : std_logic := '0';

  -- Core A inputs
  signal x_a : sd_digit_t := SD_ZERO;
  signal y_a : sd_digit_t := SD_ZERO;

  -- Core B inputs
  signal x_b : sd_digit_t := SD_ZERO;
  signal y_b : sd_digit_t := SD_ZERO;

  -- Core outputs
  signal p_a     : sd_digit_t;
  signal p_a_v   : std_logic;

  signal p_b     : sd_digit_t;
  signal p_b_v   : std_logic;

  -- Debug taps (unused, but must be connected)
  signal dbg_w_reg_a     : w_fixed_t;
  signal dbg_w_next_a    : w_fixed_t;
  signal dbg_h1_term_a   : w_fixed_t;
  signal dbg_v_term_a    : v_fixed_t;
  signal dbg_v_hat_a     : v_hat_t;
  signal dbg_p_raw_a     : sd_digit_t;
  signal dbg_init_mode_a : std_logic;

  signal dbg_w_reg_b     : w_fixed_t;
  signal dbg_w_next_b    : w_fixed_t;
  signal dbg_h1_term_b   : w_fixed_t;
  signal dbg_v_term_b    : v_fixed_t;
  signal dbg_v_hat_b     : v_hat_t;
  signal dbg_p_raw_b     : sd_digit_t;
  signal dbg_init_mode_b : std_logic;

begin

  clk <= not clk after CLK_PERIOD/2;

  -- ==========================================================
  -- Two identical multiplier cores
  -- ==========================================================
  u_mul_a : entity work.new_msdf_core_seq_r2_dbg_clean
    port map (
      clk          => clk,
      rst_n        => rst_n,
      ce           => ce,
      x_digit_in   => x_a,
      y_digit_in   => y_a,
      in_valid     => in_valid,
      p_digit_out  => p_a,
      out_valid    => p_a_v,

      dbg_w_reg     => dbg_w_reg_a,
      dbg_w_next    => dbg_w_next_a,
      dbg_h1_term   => dbg_h1_term_a,
      dbg_v_term    => dbg_v_term_a,
      dbg_v_hat     => dbg_v_hat_a,
      dbg_p_raw     => dbg_p_raw_a,
      dbg_init_mode => dbg_init_mode_a
    );

  u_mul_b : entity work.new_msdf_core_seq_r2_dbg_clean
    port map (
      clk          => clk,
      rst_n        => rst_n,
      ce           => ce,
      x_digit_in   => x_b,
      y_digit_in   => y_b,
      in_valid     => in_valid,
      p_digit_out  => p_b,
      out_valid    => p_b_v,

      dbg_w_reg     => dbg_w_reg_b,
      dbg_w_next    => dbg_w_next_b,
      dbg_h1_term   => dbg_h1_term_b,
      dbg_v_term    => dbg_v_term_b,
      dbg_v_hat     => dbg_v_hat_b,
      dbg_p_raw     => dbg_p_raw_b,
      dbg_init_mode => dbg_init_mode_b
    );

  -- ==========================================================
  -- Stimulus
  -- ==========================================================
  stim : process
    variable seed : integer := 987654321;

    -- 31-bit safe subtype for XOR mixing (stays < 2^31)
    subtype u31_t is unsigned(30 downto 0);

    function next_seed(s : integer) return integer is
      variable t : integer;
    begin
      t := (s * 1103515245 + 12345) mod 2147483647;
      if t < 0 then t := -t; end if;
      return t;
    end function;

    function mix_seed(s : integer; c : u31_t) return integer is
      variable su : u31_t;
      variable mu : u31_t;
    begin
      -- s is always non-negative in this TB
      su := to_unsigned(natural(s), 31);
      mu := su xor c;
      return to_integer(mu); -- always 0 .. 2^31-1
    end function;

    function rand_digit_from_seed(s : integer) return integer is
      -- returns -1,0,+1
    begin
      return (s mod 3) - 1;
    end function;

    function make_different(a : integer) return integer is
      -- pick a legal digit different from a (a ∈ {-1,0,+1})
    begin
      if a = 0 then
        return 1;
      else
        return 0;
      end if;
    end function;

    procedure tick is
    begin
      wait until rising_edge(clk);
      wait for 1 ns;
    end procedure;

    procedure reset_all is
    begin
      rst_n    <= '0';
      ce       <= '1';
      in_valid <= '0';
      x_a      <= SD_ZERO;
      y_a      <= SD_ZERO;
      x_b      <= SD_ZERO;
      y_b      <= SD_ZERO;
      tick; tick;
      rst_n <= '1';
      tick;
    end procedure;

    procedure run_case(constant label_s : in string) is
      variable j          : integer;
      variable prefix_len : integer;  -- (j + δ) accepted digits identical

      variable cycles      : integer := 0;
      variable cycle_limit : integer := 1200000;

      variable acc_in  : integer := 0; -- accepted input digits (shared)
      variable acc_out : integer := 0; -- observed output digits (shared)

      -- RNG streams for A
      variable sxA : integer;
      variable syA : integer;

      -- RNG streams for B (used only AFTER divergence)
      variable sxB2 : integer;
      variable syB2 : integer;

      -- current digits as integers
      variable dxA : integer;
      variable dyA : integer;
      variable dxB : integer;
      variable dyB : integer;

      -- planned control for NEXT edge
      variable ce_n    : std_logic;
      variable valid_n : std_logic;
      variable accept  : boolean;

      -- compare bookkeeping
      variable gotA : integer;
      variable gotB : integer;

      variable forced_div_once : boolean := false;

      -- 31-bit constants (all < 2^31, safe for integer conversion)
      constant C_SXA  : u31_t := to_unsigned(16#13579BDF#, 31);
      constant C_SYA  : u31_t := to_unsigned(16#2468ACE0#, 31);
      constant C_SXB2 : u31_t := to_unsigned(16#0F0F0F0F#, 31);
      constant C_SYB2 : u31_t := to_unsigned(16#70F0F0F0#, 31);  -- safe (MSB=0)
    begin
      reset_all;

      -- choose j in [1 .. OUT_DIGITS_C-1]
      seed := next_seed(seed);
      j := 1 + (seed mod (OUT_DIGITS_C - 1));
      prefix_len := j + ONLINE_DELAY_MUL;

      report "STEP13 START " & label_s &
             " j=" & integer'image(j) &
             " delta=" & integer'image(ONLINE_DELAY_MUL) &
             " prefix_len(j+delta)=" & integer'image(prefix_len) &
             " IN=" & integer'image(IN_DIGITS_C) &
             " OUT=" & integer'image(OUT_DIGITS_C)
        severity note;

      -- init seeds (deterministic, varied per case) without illegal integer XOR
      seed := next_seed(seed);
      sxA  := mix_seed(seed, C_SXA);
      seed := next_seed(seed);
      syA  := mix_seed(seed, C_SYA);

      seed := next_seed(seed);
      sxB2 := mix_seed(seed, C_SXB2);
      seed := next_seed(seed);
      syB2 := mix_seed(seed, C_SYB2);

      dxA := 0; dyA := 0; dxB := 0; dyB := 0;
      forced_div_once := false;

      -- stable initial drive
      x_a <= SD_ZERO; y_a <= SD_ZERO;
      x_b <= SD_ZERO; y_b <= SD_ZERO;

      while (acc_in < IN_DIGITS_C) or (acc_out < OUT_DIGITS_C) loop
        cycles := cycles + 1;
        if cycles > cycle_limit then
          report "STEP13 TIMEOUT " & label_s &
                 " cycles=" & integer'image(cycles) &
                 " acc_in=" & integer'image(acc_in) &
                 " acc_out=" & integer'image(acc_out) &
                 " p_a_v=" & std_logic'image(p_a_v) &
                 " p_b_v=" & std_logic'image(p_b_v) &
                 " initA=" & std_logic'image(dbg_init_mode_a) &
                 " initB=" & std_logic'image(dbg_init_mode_b)
            severity error;
          assert false report "STEP13 TB ERROR: timeout in " & label_s severity failure;
        end if;

        -- shared random stall pattern
        seed := next_seed(seed);
        if (seed mod 5) = 0 then
          ce_n := '0';
        else
          ce_n := '1';
        end if;

        seed := next_seed(seed);
        if (seed mod 3) = 0 then
          valid_n := '0';
        else
          valid_n := '1';
        end if;

        -- stop presenting new inputs after IN digits accepted
        if acc_in >= IN_DIGITS_C then
          valid_n := '0';
          ce_n    := '1';
        end if;

        ce       <= ce_n;
        in_valid <= valid_n;

        accept := (ce_n = '1') and (valid_n = '1') and (acc_in < IN_DIGITS_C);

        -- If next edge will ACCEPT, compute digits for that accepted step
        if accept then
          -- A digits
          sxA := next_seed(sxA);
          syA := next_seed(syA);
          dxA := rand_digit_from_seed(sxA);
          dyA := rand_digit_from_seed(syA);

          if acc_in < prefix_len then
            -- identical prefix
            dxB := dxA;
            dyB := dyA;
          else
            -- diverge after prefix
            sxB2 := next_seed(sxB2);
            syB2 := next_seed(syB2);
            dxB  := rand_digit_from_seed(sxB2);
            dyB  := rand_digit_from_seed(syB2);

            -- force at least one guaranteed divergence on the first diverging accepted step
            if (not forced_div_once) then
              if dxB = dxA then dxB := make_different(dxA); end if;
              if dyB = dyA then dyB := make_different(dyA); end if;
              forced_div_once := true;
            end if;
          end if;

          x_a <= to_sd_digit(dxA);
          y_a <= to_sd_digit(dyA);
          x_b <= to_sd_digit(dxB);
          y_b <= to_sd_digit(dyB);
        end if;

        tick;

        -- out_valid alignment must match between both cores
        assert p_a_v = p_b_v
          report "STEP13 TB ERROR: out_valid mismatch between cores in " & label_s &
                 " acc_in=" & integer'image(acc_in) &
                 " acc_out=" & integer'image(acc_out)
          severity failure;

        -- compare first j output digits
        if p_a_v = '1' then
          acc_out := acc_out + 1;

          if acc_out <= j then
            gotA := sd_to_integer(p_a);
            gotB := sd_to_integer(p_b);
            assert gotA = gotB
              report "STEP13 TB ERROR: ONLINE CAUSALITY VIOLATION in " & label_s &
                     " j=" & integer'image(j) &
                     " out_idx=" & integer'image(acc_out) &
                     " gotA=" & integer'image(gotA) &
                     " gotB=" & integer'image(gotB) &
                     " prefix_len=" & integer'image(prefix_len) &
                     " acc_in_now=" & integer'image(acc_in)
              severity failure;
          end if;

          assert acc_out <= OUT_DIGITS_C
            report "STEP13 TB ERROR: produced > OUT_DIGITS_C outputs in " & label_s &
                   " acc_out=" & integer'image(acc_out)
            severity failure;
        end if;

        -- count accepted inputs after the tick (for the cycle that just happened)
        if accept then
          acc_in := acc_in + 1;
        end if;

      end loop;

      assert forced_div_once
        report "STEP13 TB ERROR: divergence was never forced (unexpected) in " & label_s
        severity failure;

      report "PASS STEP13 " & label_s &
             " j=" & integer'image(j) &
             " prefix_len=" & integer'image(prefix_len) &
             " acc_in=" & integer'image(acc_in) &
             " acc_out=" & integer'image(acc_out)
        severity note;

      -- small gap between cases
      ce       <= '1';
      in_valid <= '0';
      x_a      <= SD_ZERO; y_a <= SD_ZERO;
      x_b      <= SD_ZERO; y_b <= SD_ZERO;
      tick;
    end procedure;

  begin
    report "========================================" severity note;
    report "STEP13 ONLINE CAUSALITY TB START" severity note;
    report "Two-core A/B compare: first j outputs must match if first (j+delta) accepted inputs match." severity note;
    report "OUT=" & integer'image(OUT_DIGITS_C) &
           " IN="  & integer'image(IN_DIGITS_C) &
           " DELTA=" & integer'image(ONLINE_DELAY_MUL) &
           " CASES=" & integer'image(NUM_CASES_C)
      severity note;
    report "========================================" severity note;

    for k in 1 to NUM_CASES_C loop
      run_case("CASE_" & integer'image(k));
    end loop;

    report "TB PASSED: STEP13 online-causality property holds for all cases"
      severity note;

    wait;
  end process;

end architecture;
