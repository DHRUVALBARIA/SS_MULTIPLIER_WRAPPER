library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

-- ============================================================================
-- Testbench: STEP12 Full-Chain I/O Integration (Radix-2 MSDF multiplier path)
--
-- Purpose
--   End-to-end “plumbing” verification from fixed-point inputs to a fixed-point
--   product using the real generator/FIFO/core/reconstructor blocks together.
--   This is an integration TB (connectivity + handshake composition), not a
--   deep arithmetic proof of the core (that is covered by Step9/10/11).
--
-- Chain under test
--   1) sfix_to_msdf2_stream_r2   (X)   : fixed-point x_in -> MSDF digits
--   2) sfix_to_msdf2_stream_r2   (Y)   : fixed-point y_in -> MSDF digits
--   3) sd_digit_fifo_r2          (X)   : buffers X digits (push on x_valid pulse)
--   4) sd_digit_fifo_r2          (Y)   : buffers Y digits (push on y_valid pulse)
--   5) new_msdf_core_seq_r2_dbg_clean  : consumes one (x,y) digit pair per step
--   6) msdf_mul_otfc_recon_r2          : reconstructs OUT digits to fixed-point
--
-- What it verifies (integration contracts)
--   . Generator-to-FIFO correctness at system level:
--     - Generator valid pulses drive FIFO push
--     - Advance to generators is stalled when FIFO is full (no overflow)
--     - Exactly IN_DIGITS_C digits are pushed into each FIFO per case
--
--   . FIFO-to-core step composition:
--     - Core steps only when BOTH FIFOs have data
--     - X and Y pops are always paired (no skew between operands)
--     - Exactly IN_DIGITS_C paired pops occur per case (i.e., IN accepted steps)
--
--   . Core-to-recon end-to-end output completion:
--     - Core produces exactly OUT_DIGITS_C output digits per case
--       (because IN = OUT + ONLINE_DELAY_MUL)
--     - Reconstructor consumes all produced digits and reaches recon_len = OUT
--     - FIFOs are empty at the end of the case (no stuck digits)
--
--   . Numerical end-to-end sanity:
--     - Final reconstructed fixed-point value matches a clamped fixed reference
--       within BOUND_C LSBs in w_fixed scaling (2^W_FRAC_BITS).
--
-- Stimulus / stall model
--   . CE is held at '1' (this TB does NOT stress ce=0 bursts; Step9/11 do that).
--   . Random stalls are applied to:
--     - allow_adv_x / allow_adv_y : stalls generator advance (input production)
--     - allow_popmul              : stalls multiplier consumption (paired pop)
--   . Backpressure policy:
--     - Generator advance only fires when FIFO is not full.
--     - Multiplier pop only fires when both FIFOs are non-empty.
--
-- Notes / limitations (by design)
--   . This TB does not log digits to prove “no drop/dup/reorder” across the full
--     chain. It relies on:
--     - tb_sfix_to_msdf2_stream_r2 for generator correctness
--     - tb_sd_digit_fifo_r2 for FIFO integrity
--     - Step9/10/11 for core stream contract + invariants under stalls
--     The Step12 value is verifying that the real blocks compose correctly.
--   . The recon path is not backpressured here (recon ce=1, in_valid=p_valid).
--     Output-side buffering/backpressure is covered in later wrapper-level TBs.
-- ============================================================================

entity tb_step12_full_chain_r2 is
end entity;

architecture tb of tb_step12_full_chain_r2 is

  constant CLK_PERIOD   : time    := 10 ns;

  constant OUT_DIGITS_C : integer := 24;
  constant IN_DIGITS_C  : integer := OUT_DIGITS_C + ONLINE_DELAY_MUL;  -- OUT + δ

  constant FIFO_DEPTH_C : integer := 32;
  constant BOUND_C      : integer := 2;  -- LSBs in w_fixed scaling (2^W_FRAC_BITS)

  signal clk   : std_logic := '0';
  signal rst_n : std_logic := '0';
  signal ce    : std_logic := '1';  -- CE held at 1 for Step12

  --------------------------------------------------------------------------
  -- X generator
  --------------------------------------------------------------------------
  signal start_x : std_logic := '0';
  signal adv_x   : std_logic := '0';
  signal x_in    : w_fixed_t := (others => '0');
  signal x_digit : sd_digit_t;
  signal x_valid : std_logic;
  signal x_done  : std_logic;
  signal x_busy  : std_logic;

  --------------------------------------------------------------------------
  -- Y generator
  --------------------------------------------------------------------------
  signal start_y : std_logic := '0';
  signal adv_y   : std_logic := '0';
  signal y_in    : w_fixed_t := (others => '0');
  signal y_digit : sd_digit_t;
  signal y_valid : std_logic;
  signal y_done  : std_logic;
  signal y_busy  : std_logic;

  --------------------------------------------------------------------------
  -- X FIFO
  --------------------------------------------------------------------------
  signal x_push    : std_logic := '0';
  signal x_pop     : std_logic := '0';
  signal x_dout    : sd_digit_t;
  signal x_empty   : std_logic;
  signal x_full    : std_logic;
  signal x_count   : integer range 0 to FIFO_DEPTH_C;
  signal x_push_ok : std_logic;
  signal x_pop_ok  : std_logic;

  --------------------------------------------------------------------------
  -- Y FIFO
  --------------------------------------------------------------------------
  signal y_push    : std_logic := '0';
  signal y_pop     : std_logic := '0';
  signal y_dout    : sd_digit_t;
  signal y_empty   : std_logic;
  signal y_full    : std_logic;
  signal y_count   : integer range 0 to FIFO_DEPTH_C;
  signal y_push_ok : std_logic;
  signal y_pop_ok  : std_logic;

  --------------------------------------------------------------------------
  -- Multiplier
  --------------------------------------------------------------------------
  signal mul_in_valid : std_logic := '0';
  signal p_digit      : sd_digit_t;
  signal p_valid      : std_logic;

  -- Debug taps
  signal dbg_w_reg     : w_fixed_t;
  signal dbg_w_next    : w_fixed_t;
  signal dbg_h1_term   : w_fixed_t;
  signal dbg_v_term    : v_fixed_t;
  signal dbg_v_hat     : v_hat_t;
  signal dbg_p_raw     : sd_digit_t;
  signal dbg_init_mode : std_logic;

  --------------------------------------------------------------------------
  -- Reconstructor
  --------------------------------------------------------------------------
  signal recon_start  : std_logic := '0';
  signal recon_out    : w_fixed_t;
  signal recon_out_v  : std_logic;
  signal recon_len    : integer range 0 to OUT_DIGITS_C;

  --------------------------------------------------------------------------
  -- Stall knobs (TB only)
  --------------------------------------------------------------------------
  signal allow_adv_x   : std_logic := '1';
  signal allow_adv_y   : std_logic := '1';
  signal allow_popmul  : std_logic := '1';

  --------------------------------------------------------------------------
  -- Advance request latching
  --------------------------------------------------------------------------
  signal req_x      : std_logic := '0';
  signal req_y      : std_logic := '0';
  signal fire_adv_x : std_logic := '0';
  signal fire_adv_y : std_logic := '0';

  signal pop_mul : std_logic;

begin

  clk <= not clk after CLK_PERIOD/2;

  --------------------------------------------------------------------------
  -- Generators
  --------------------------------------------------------------------------
  u_gen_x : entity work.sfix_to_msdf2_stream_r2
    generic map ( N_DIGITS => IN_DIGITS_C )
    port map (
      clk       => clk,
      rst_n     => rst_n,
      ce        => ce,
      start     => start_x,
      advance   => adv_x,
      x_in      => x_in,
      digit_out => x_digit,
      valid     => x_valid,
      done      => x_done,
      busy      => x_busy
    );

  u_gen_y : entity work.sfix_to_msdf2_stream_r2
    generic map ( N_DIGITS => IN_DIGITS_C )
    port map (
      clk       => clk,
      rst_n     => rst_n,
      ce        => ce,
      start     => start_y,
      advance   => adv_y,
      x_in      => y_in,
      digit_out => y_digit,
      valid     => y_valid,
      done      => y_done,
      busy      => y_busy
    );

  --------------------------------------------------------------------------
  -- FIFOs
  --------------------------------------------------------------------------
  u_fifo_x : entity work.sd_digit_fifo_r2
    generic map ( DEPTH => FIFO_DEPTH_C )
    port map (
      clk     => clk,
      rst_n   => rst_n,
      ce      => ce,
      push    => x_push,
      din     => x_digit,
      pop     => x_pop,
      dout    => x_dout,
      empty   => x_empty,
      full    => x_full,
      count   => x_count,
      push_ok => x_push_ok,
      pop_ok  => x_pop_ok
    );

  u_fifo_y : entity work.sd_digit_fifo_r2
    generic map ( DEPTH => FIFO_DEPTH_C )
    port map (
      clk     => clk,
      rst_n   => rst_n,
      ce      => ce,
      push    => y_push,
      din     => y_digit,
      pop     => y_pop,
      dout    => y_dout,
      empty   => y_empty,
      full    => y_full,
      count   => y_count,
      push_ok => y_push_ok,
      pop_ok  => y_pop_ok
    );

  --------------------------------------------------------------------------
  -- Push rule: FIFO push comes from generator valid pulse
  --------------------------------------------------------------------------
  x_push <= x_valid;
  y_push <= y_valid;

  --------------------------------------------------------------------------
  -- Pop rule: multiplier consumes only when both have data
  --------------------------------------------------------------------------
  pop_mul <= '1' when (allow_popmul = '1') and (x_empty = '0') and (y_empty = '0') else '0';

  x_pop <= pop_mul;
  y_pop <= pop_mul;
  mul_in_valid <= pop_mul;

  --------------------------------------------------------------------------
  -- Advance request latching
  -- Policy: only advance when generator is busy and FIFO is not full.
  -- req_x/req_y stay asserted until an advance fires, and are re-armed after
  -- each accepted FIFO push (push_ok), while generator remains busy.
  --------------------------------------------------------------------------
  fire_adv_x <= '1' when (req_x = '1') and (allow_adv_x = '1') and (x_busy = '1') and (x_full = '0') else '0';
  fire_adv_y <= '1' when (req_y = '1') and (allow_adv_y = '1') and (y_busy = '1') and (y_full = '0') else '0';

  adv_x <= fire_adv_x;
  adv_y <= fire_adv_y;

  process(clk)
    variable nx : std_logic;
    variable ny : std_logic;
  begin
    if rising_edge(clk) then
      if rst_n = '0' then
        req_x <= '0';
        req_y <= '0';
      else
        nx := req_x;
        ny := req_y;

        if start_x = '1' then nx := '1'; end if;
        if start_y = '1' then ny := '1'; end if;

        if (x_push_ok = '1') and (x_busy = '1') then nx := '1'; end if;
        if (y_push_ok = '1') and (y_busy = '1') then ny := '1'; end if;

        if fire_adv_x = '1' then nx := '0'; end if;
        if fire_adv_y = '1' then ny := '0'; end if;

        req_x <= nx;
        req_y <= ny;
      end if;
    end if;
  end process;

  --------------------------------------------------------------------------
  -- Multiplier core (unchanged)
  --------------------------------------------------------------------------
  u_mul : entity work.new_msdf_core_seq_r2_dbg_clean
    port map (
      clk          => clk,
      rst_n        => rst_n,
      ce           => ce,
      x_digit_in   => x_dout,
      y_digit_in   => y_dout,
      in_valid     => mul_in_valid,
      p_digit_out  => p_digit,
      out_valid    => p_valid,

      dbg_w_reg     => dbg_w_reg,
      dbg_w_next    => dbg_w_next,
      dbg_h1_term   => dbg_h1_term,
      dbg_v_term    => dbg_v_term,
      dbg_v_hat     => dbg_v_hat,
      dbg_p_raw     => dbg_p_raw,
      dbg_init_mode => dbg_init_mode
    );

  --------------------------------------------------------------------------
  -- Reconstructor
  --------------------------------------------------------------------------
  u_recon : entity work.msdf_mul_otfc_recon_r2
    generic map (
      CA_BITS    => 28,
      MAX_DIGITS => OUT_DIGITS_C
    )
    port map (
      clk         => clk,
      rst_n       => rst_n,
      ce          => ce,
      start       => recon_start,
      in_valid    => p_valid,
      d_in        => p_digit,
      recon_out   => recon_out,
      out_valid   => recon_out_v,
      digit_count => recon_len
    );

  --------------------------------------------------------------------------
  -- TB stimulus
  --------------------------------------------------------------------------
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
      rst_n       <= '0';
      start_x     <= '0';
      start_y     <= '0';
      recon_start <= '0';
      allow_adv_x <= '1';
      allow_adv_y <= '1';
      allow_popmul<= '1';
      x_in        <= W_ZERO;
      y_in        <= W_ZERO;
      tick; tick;
      rst_n <= '1';
      tick;
    end procedure;

    procedure run_case(xv : w_fixed_t; yv : w_fixed_t; constant label_s : in string) is
      variable cycles       : integer := 0;
      variable cycle_limit  : integer := 600000;

      variable x_push_cnt   : integer := 0;
      variable y_push_cnt   : integer := 0;
      variable mul_step_cnt : integer := 0;
      variable p_out_cnt    : integer := 0;

      variable last_recon_i : integer := 0;

      variable x_ci   : integer;
      variable y_ci   : integer;
      variable ref_i  : integer;
      variable out_i  : integer;
      variable diff_i : integer;

      constant ONE_I : integer := 2**W_FRAC_BITS;

      variable done_all : boolean;
    begin
      -- Per-case reset: clears FIFOs, request latches, core init, recon state
      reset_all;

      ce <= '1';
      x_in <= xv;
      y_in <= yv;

      start_x     <= '1';
      start_y     <= '1';
      recon_start <= '1';
      tick;
      start_x     <= '0';
      start_y     <= '0';
      recon_start <= '0';

      loop
        cycles := cycles + 1;
        if cycles > cycle_limit then
          report "STEP12 TIMEOUT SNAPSHOT " & label_s &
                 " x_push_cnt=" & integer'image(x_push_cnt) &
                 " y_push_cnt=" & integer'image(y_push_cnt) &
                 " mul_steps="  & integer'image(mul_step_cnt) &
                 " p_out="      & integer'image(p_out_cnt) &
                 " recon_len="  & integer'image(recon_len) &
                 " x_cnt="      & integer'image(x_count) &
                 " y_cnt="      & integer'image(y_count) &
                 " req_x="      & std_logic'image(req_x) &
                 " req_y="      & std_logic'image(req_y) &
                 " x_busy="     & std_logic'image(x_busy) &
                 " y_busy="     & std_logic'image(y_busy) &
                 " init="       & std_logic'image(dbg_init_mode)
            severity error;

          assert false report "STEP12 TB ERROR: timeout in " & label_s severity failure;
        end if;

        -- stalls (no ce stalls in Step12)
        seed := next_seed(seed);
        if (seed mod 3) = 0 then allow_adv_x <= '0'; else allow_adv_x <= '1'; end if;

        seed := next_seed(seed);
        if (seed mod 3) = 0 then allow_adv_y <= '0'; else allow_adv_y <= '1'; end if;

        seed := next_seed(seed);
        if (seed mod 3) = 0 then allow_popmul <= '0'; else allow_popmul <= '1'; end if;

        tick;

        if x_push_ok = '1' then x_push_cnt := x_push_cnt + 1; end if;
        if y_push_ok = '1' then y_push_cnt := y_push_cnt + 1; end if;

        if (x_pop_ok = '1') or (y_pop_ok = '1') then
          assert x_pop_ok = y_pop_ok
            report "STEP12 TB ERROR: pop_ok mismatch X vs Y in " & label_s
            severity failure;
        end if;

        if (x_pop_ok = '1') and (y_pop_ok = '1') then
          mul_step_cnt := mul_step_cnt + 1;
        end if;

        if p_valid = '1' then
          p_out_cnt := p_out_cnt + 1;
        end if;

        if recon_out_v = '1' then
          last_recon_i := to_integer(recon_out);
        end if;

        -- Safety: core must not emit more than OUT digits for this run
        assert p_out_cnt <= OUT_DIGITS_C
          report "STEP12 TB ERROR: core produced > OUT digits (missing init reset?) " & label_s &
                 " p_out_cnt=" & integer'image(p_out_cnt)
          severity failure;

        done_all :=
          (x_push_cnt   = IN_DIGITS_C) and
          (y_push_cnt   = IN_DIGITS_C) and
          (mul_step_cnt = IN_DIGITS_C) and
          (recon_len    = OUT_DIGITS_C) and
          (p_out_cnt    = OUT_DIGITS_C) and
          (x_empty      = '1') and
          (y_empty      = '1');

        exit when done_all;
      end loop;

      x_ci  := clamp_int(to_integer(xv));
      y_ci  := clamp_int(to_integer(yv));
      ref_i := (x_ci * y_ci) / ONE_I;

      out_i  := last_recon_i;
      diff_i := abs_i(out_i - ref_i);

      assert diff_i <= BOUND_C
        report "STEP12 TB ERROR: numeric mismatch " & label_s &
               " out=" & integer'image(out_i) &
               " ref=" & integer'image(ref_i) &
               " diff=" & integer'image(diff_i) &
               " bound=" & integer'image(BOUND_C)
        severity failure;

      report "PASS STEP12: " & label_s &
             " OUT=" & integer'image(OUT_DIGITS_C) &
             " IN="  & integer'image(IN_DIGITS_C) &
             " out=" & integer'image(out_i) &
             " ref=" & integer'image(ref_i) &
             " diff=" & integer'image(diff_i)
        severity note;

      allow_adv_x <= '1';
      allow_adv_y <= '1';
      allow_popmul<= '1';
      tick;
    end procedure;

    variable xv_v : w_fixed_t;
    variable yv_v : w_fixed_t;

  begin
    report "========================================" severity note;
    report "STEP12 FULL-CHAIN I/O TEST START (V5)" severity note;
    report "Per-case reset enabled (matches Step11 behavior)." severity note;
    report "OUT=" & integer'image(OUT_DIGITS_C) &
           " IN=" & integer'image(IN_DIGITS_C) &
           " DELTA=" & integer'image(ONLINE_DELAY_MUL)
      severity note;
    report "========================================" severity note;

    run_case(to_signed(0, W_TOTAL_BITS), to_signed(0, W_TOTAL_BITS), "DIR_0x0");
    run_case(to_signed( 2**(W_FRAC_BITS-1), W_TOTAL_BITS), to_signed( 2**(W_FRAC_BITS-1), W_TOTAL_BITS), "DIR_0p5x0p5");
    run_case(to_signed(-2**(W_FRAC_BITS-1), W_TOTAL_BITS), to_signed( 2**(W_FRAC_BITS-1), W_TOTAL_BITS), "DIR_-0p5x0p5");

    for i in 1 to 200 loop
      seed := next_seed(seed);
      xv_v := seed_to_wfixed(seed);
      seed := next_seed(seed);
      yv_v := seed_to_wfixed(seed);
      run_case(xv_v, yv_v, "RAND_" & integer'image(i));
    end loop;

    report "TB PASSED: STEP12 full-chain I/O test OK" severity note;
    wait;
  end process;

end architecture;