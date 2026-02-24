
---- this is the step9 test bench and also verified with the main core msdf_dbg_clean core file so untill this there is no change in the core file so continue with the main core 
-- ============================================================================
-- Testbench: STEP9 Long-run Heavy-Stall Stress (Radix-2 MSDF serial-serial mul)
--
-- Purpose
--   Catch rare timing/handshake bugs that only appear under aggressive stalls:
--   long ce=0 bursts, long recon stalls (FIFO pressure), and alternating stall
--   patterns (1010...). This is a robustness test, not just arithmetic sanity.
--
-- What it verifies
--   1) Output contract:
--        - out_valid must only assert on an accepted step (ce=1 & in_valid=1)
--        - after init delay (ONLINE_DELAY_MUL), each accepted step must produce
--          exactly one output digit (no missing/extra digits)
--        - p_digit_out must always be a legal signed digit {-1,0,+1} when valid
--        - no output is allowed during reset
--   2) Stream integrity under stalls:
--        - FIFO must not overflow even with small depth (pressure ON)
--        - no digit drop/dup/reorder between core output and recon input
--   3) Numerical correctness:
--        - digit stream is reconstructed (OTFC recon) and compared against a
--          fixed-point reference product within a conservative tail bound.
--
-- Method
--   Drives fractional MSD-first digit streams for x and y (N_IN_DIGITS_TB),
--   accepts exactly (N_IN_DIGITS_TB + ONLINE_DELAY_MUL) steps, applies heavy
--   random + bursty stalls to core_ce and recon_ce, reconstructs N_OUT digits,
--   and checks both protocol and numeric correctness per case.
--
-- Notes
--   - A startup warning about v_hat containing U/X at time 0 can occur before a
--     clean reset/valid activity. It is not considered a functional failure as
--     long as post-reset behavior satisfies the checks above.
--   - Core under test is the "LOCKED" clean version; new fixes should go into a
--     separate clean_v2 core to avoid breaking the known-good baseline.
-- ============================================================================



library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

entity tb_step9_regression_random_longrun_stress is
end entity;

architecture tb of tb_step9_regression_random_longrun_stress is

  constant CLK_PERIOD : time := 10 ns;

  -- ====== CONFIG ======
  constant N_IN_DIGITS_TB      : integer := 16;
  constant N_OUT_DIGITS_TB     : integer := 16;
  constant DELTA_TB            : integer := ONLINE_DELAY_MUL;
  constant TOTAL_ACCEPT_STEPS  : integer := N_IN_DIGITS_TB + DELTA_TB;

  constant N_CASES_PER_SEED    : integer := 4000;   -- raise later (10000+) once stable
  constant N_SEEDS             : integer := 1;
  constant MAX_CYCLES_PER_CASE : integer := 200000;

  -- small depth on purpose (pressure)
  constant FIFO_DEPTH          : integer := 12;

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

  -- ====== MONITOR COUNTERS (single source of truth) ======
  signal acc_steps_s : integer range 0 to TOTAL_ACCEPT_STEPS := 0;
  signal in_idx_s    : integer range 0 to N_IN_DIGITS_TB     := 0;

begin

  clk <= not clk after CLK_PERIOD/2;

  ---------------------------------------------------------------------------
  -- DUT core (LOCKED VERSION)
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
      out_valid   => out_valid,

      dbg_w_reg     => open,
      dbg_w_next    => open,
      dbg_h1_term   => open,
      dbg_v_term    => open,
      dbg_v_hat     => open,
      dbg_p_raw     => open,
      dbg_init_mode => open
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
  -- SINGLE authoritative monitor + FIFO update + strict timing checks
  ---------------------------------------------------------------------------
  fifo_mon : process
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

    variable step_taken  : boolean;
    variable post_init   : boolean;
    variable acc_old     : integer;
  begin
    wait until rising_edge(clk);

    -- settle regs + port assigns
    wait for 0 ns;
    wait for 0 ns;

    if rst_n = '0' then
      assert out_valid = '0'
        report "TB FAIL: out_valid asserted during reset"
        severity failure;
    end if;

    if (rst_n = '0') or (recon_start = '1') then
      fifo_mem   <= (others => SD_ZERO);
      fifo_wr    <= 0;
      fifo_rd    <= 0;
      fifo_count <= 0;

      acc_steps_s <= 0;
      in_idx_s    <= 0;

      push_count_v := 0;
      pop_count_v  := 0;

    else
      step_taken := (core_ce = '1') and (in_valid = '1');
      acc_old    := acc_steps_s;

      post_init := (acc_old >= DELTA_TB);

      if out_valid = '1' then
        assert step_taken
          report "CORE/TB FAIL: out_valid=1 but no accepted step (ce/in_valid not both 1)"
          severity failure;

        assert post_init
          report "CORE/TB FAIL: out_valid=1 during init phase (acc_old=" & integer'image(acc_old) & ")"
          severity failure;

        assert is_valid_sd_digit(p_digit_out)
          report "TB FAIL: illegal p_digit_out when out_valid=1"
          severity failure;
      end if;

      if step_taken and post_init then
        assert out_valid = '1'
          report "CORE/TB FAIL: missing out_valid on post-init accepted step (acc_old=" & integer'image(acc_old) & ")"
          severity failure;
      end if;

      if step_taken then
        if acc_steps_s < TOTAL_ACCEPT_STEPS then
          acc_steps_s <= acc_steps_s + 1;
        end if;

        if in_idx_s < N_IN_DIGITS_TB then
          in_idx_s <= in_idx_s + 1;
        end if;
      end if;

      do_pop  := (recon_ce = '1') and (fifo_count > 0);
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
          report "TB FAIL: FIFO overflow (true overflow: push happened when full)"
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

  ---------------------------------------------------------------------------
  -- Stimulus: heavy stalls + safe backpressure (VHDL-2002 safe)
  ---------------------------------------------------------------------------
  stim : process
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

    procedure run_one_case(label_s : string; xv : integer; yv : integer; variable s : inout integer) is
      variable cyc       : integer;
      variable ref_i     : integer;
      variable out_i     : integer;
      variable bnd_final : integer;

      variable core_burst0  : integer := 0;
      variable recon_burst0 : integer := 0;
      variable alt_len      : integer := 0;
      variable alt_phase    : std_logic := '0';

      variable core_pat  : std_logic;
      variable recon_pat : std_logic;

      variable want_step : boolean;
      variable will_push : boolean;
      variable will_pop  : boolean;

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

        -- ===== heavy stall patterns =====
        if alt_len > 0 then
          alt_phase := not alt_phase;
          core_pat  := alt_phase;
          recon_pat := not alt_phase;
          alt_len   := alt_len - 1;
        else
          s := next_seed(s);
          if (s mod 200) = 0 then
            alt_len   := 40;
            alt_phase := '0';
          end if;

          -- core bursts off
          if core_burst0 > 0 then
            core_pat    := '0';
            core_burst0 := core_burst0 - 1;
          else
            s := next_seed(s);
            if (s mod 100) < 8 then
              core_burst0 := 5 + (s mod 16); -- 5..20 cycles off
              core_pat    := '0';
            else
              s := next_seed(s);
              r10 := s mod 10;
              if r10 < 7 then
                core_pat := '1';
              else
                core_pat := '0';
              end if;
            end if;
          end if;

          -- recon bursts off (pressure creator)
          if recon_burst0 > 0 then
            recon_pat    := '0';
            recon_burst0 := recon_burst0 - 1;
          else
            s := next_seed(s);
            if (s mod 100) < 12 then
              recon_burst0 := 8 + (s mod 24); -- 8..31 cycles off
              recon_pat    := '0';
            else
              s := next_seed(s);
              r10 := s mod 10;
              if r10 < 6 then
                recon_pat := '1';
              else
                recon_pat := '0';
              end if;
            end if;
          end if;
        end if;

        -- ===== safe backpressure decision =====
        want_step := (acc_steps_s < TOTAL_ACCEPT_STEPS);

        will_push := (want_step and (core_pat = '1') and (acc_steps_s >= DELTA_TB));
        will_pop  := ((recon_pat = '1') and (fifo_count > 0));

        fifo_after := fifo_count;
        if will_pop  then fifo_after := fifo_after - 1; end if;
        if will_push then fifo_after := fifo_after + 1; end if;

        if fifo_after <= FIFO_DEPTH then
          safe_core := core_pat;
        else
          safe_core := '0';
        end if;

        -- ===== drive pins at falling edge =====
        tick_fall;

        idx_now := in_idx_s;

        if idx_now < N_IN_DIGITS_TB then
          x_digit_in <= frac_sd_digit(xv, idx_now);
          y_digit_in <= frac_sd_digit(yv, idx_now);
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

    procedure run_seed_suite(seed_id : integer) is
      variable i  : integer;
      variable xv : integer;
      variable yv : integer;
    begin
      report "========================================" severity note;
      report "STEP9 LONGRUN HEAVY-STALL STRESS seed_id=" & integer'image(seed_id) severity note;
      report "cases=" & integer'image(N_CASES_PER_SEED) severity note;
      report "FIFO_DEPTH=" & integer'image(FIFO_DEPTH) & " (pressure ON)" severity note;
      report "========================================" severity note;

      i := 0;
      while i < N_CASES_PER_SEED loop
        rand_frac_scaled(seed, xv);
        rand_frac_scaled(seed, yv);

        if (xv = 0) and (yv = 0) then
          xv := W_SCALE/2;
          yv := W_SCALE/4;
        end if;

        run_one_case("STEP9_S" & integer'image(seed_id) & "_T" & integer'image(i), xv, yv, seed);

        if (i > 0) and ((i mod 250) = 0) then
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

    report "TB PASSED: STEP9 longrun heavy-stall stress OK"
      severity note;
    wait;
  end process;

end architecture;
