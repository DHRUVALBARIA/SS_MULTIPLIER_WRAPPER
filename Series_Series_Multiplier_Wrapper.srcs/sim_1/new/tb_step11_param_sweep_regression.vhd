library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;
use work.msdf_mul_pkg_r2_tb.all;

-- ============================================================================
-- STEP11: Parameter Sweep Regression (MAC-ready certification prep)
--
-- Sweep:
--   OUT digits: 16, 19, 24, 32
--   IN digits : OUT + δ   (δ = ONLINE_DELAY_MUL = 3)
--
-- Contract validated:
--   - Accept exactly IN "accepted steps"  (ce=1 and in_valid=1)
--   - Outputs start after δ accepted steps => expected OUT = IN - δ digits
--   - FIFO integrity: no drop/dup/reorder under stalls/backpressure
--   - Debug invariants: v_hat clean/consistent, w bounded, init_mode aligned, e

--
-- Notes:
--   - Uses ONE recon instance sized for MAX_OUT; we stop per-run when recon_cnt reaches target OUT.
--   - Uses ONE FIFO memory sized for MAX_OUT+8; we emulate smaller FIFO by backpressure to cfg_fifo_eff.
-- ============================================================================

entity tb_step11_param_sweep_regression is
end entity;

architecture tb of tb_step11_param_sweep_regression is

  constant CLK_PERIOD : time := 10 ns;

  constant DELTA_C   : integer := ONLINE_DELAY_MUL;

  constant MAX_OUT_C : integer := 32;
  constant MAX_IN_C  : integer := MAX_OUT_C + DELTA_C;

  -- FIFO physical depth (must be >= medium setting)
  constant FIFO_MAX_C : integer := MAX_OUT_C + 8;

  -- OTFC recon internal accumulator width
  constant RECON_CA_BITS_C : integer := 48;

  -- Workload
  constant CASES_PER_CFG       : integer := 40;
  constant MAX_CYCLES_PER_CASE : integer := 80000;

  -- Conservative residual bound check in internal fixed domain
  -- With W_FRAC_BITS=12, W_SCALE=4096, w_fixed_t range is [-8192..8191]
  constant W_ABS_BOUND_S : integer := (2 * W_SCALE) - 1;

  --------------------------------------------------------------------
  -- Clock / reset
  --------------------------------------------------------------------
  signal clk   : std_logic := '0';
  signal rst_n : std_logic := '0';

  --------------------------------------------------------------------
  -- DUT I/O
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
  -- Config for current run (driven by stim)
  --------------------------------------------------------------------
  signal cfg_out_digits_s : integer range 1 to MAX_OUT_C := 16;
  signal cfg_in_digits_s  : integer range 1 to MAX_IN_C  := 16 + DELTA_C;
  signal cfg_fifo_eff_s   : integer range 1 to FIFO_MAX_C := 16;

  --------------------------------------------------------------------
  -- FIFO between core and recon
  --------------------------------------------------------------------
  type fifo_mem_t is array (0 to FIFO_MAX_C-1) of sd_digit_t;
  signal fifo_mem   : fifo_mem_t := (others => SD_ZERO);
  signal fifo_wr    : integer range 0 to FIFO_MAX_C-1 := 0;
  signal fifo_rd    : integer range 0 to FIFO_MAX_C-1 := 0;
  signal fifo_count : integer range 0 to FIFO_MAX_C   := 0;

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
  signal recon_cnt    : integer range 0 to MAX_OUT_C := 0;

  --------------------------------------------------------------------
  -- Authoritative counters tracked by monitor
  --------------------------------------------------------------------
  signal acc_steps_s : integer range 0 to MAX_IN_C := 0;   -- accepted steps
  signal in_idx_s    : integer range 0 to MAX_IN_C := 0;   -- input digit index (accepted-step driven)
  signal started_s   : std_logic := '0';

  -- Expose push/pop counts to stim for end-of-run asserts
  signal out_push_count_s : integer range 0 to MAX_OUT_C := 0;
  signal out_pop_count_s  : integer range 0 to MAX_OUT_C := 0;

  --------------------------------------------------------------------
  -- Digit vectors (fixed max size; per-run uses first cfg_in_digits_s entries)
  --------------------------------------------------------------------
  type digit_vec_t is array (0 to MAX_IN_C-1) of sd_digit_t;

  --------------------------------------------------------------------
  -- Helpers (TB-only)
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

  -- Conservative bound on remaining tail error after L output digits (scaled integer units)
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

  -- Reference multiply in fixed scaling (scaled by 2^W_FRAC_BITS)
  function ref_mul_fixed(xv : integer; yv : integer) return integer is
  begin
    return (xv * yv) / W_SCALE;
  end function;

begin

  --------------------------------------------------------------------
  -- Clock
  --------------------------------------------------------------------
  clk <= not clk after CLK_PERIOD/2;

  --------------------------------------------------------------------
  -- DUT core (DO NOT MODIFY)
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
  -- Recon (single instance sized to MAX_OUT_C; we stop per-run at cfg_out_digits_s)
  --------------------------------------------------------------------
  u_recon : entity work.msdf_mul_otfc_recon_r2
    generic map (
      CA_BITS    => RECON_CA_BITS_C,
      MAX_DIGITS => MAX_OUT_C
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
  fifo_dout     <= fifo_mem(fifo_rd) when fifo_count > 0 else SD_ZERO;
  recon_d_in    <= fifo_dout;
  recon_in_vld  <= '1' when (recon_ce = '1' and fifo_count > 0) else '0';

  --------------------------------------------------------------------
  -- Monitor: FIFO integrity + accepted-step counting + out_valid contract
  --------------------------------------------------------------------
  fifo_mon : process
    type sd_log_t is array (0 to MAX_OUT_C-1) of sd_digit_t;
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

      out_push_count_s <= 0;
      out_pop_count_s  <= 0;

    else
      step_taken := (core_ce = '1') and (in_valid = '1');
      acc_old    := acc_steps_s;

      post_init := (acc_old >= DELTA_C);

      -- out_valid contract (only meaningful on accepted post-init steps)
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

      -- Advance authoritative counters on accepted steps
      if step_taken then
        started_s <= '1';

        if acc_steps_s < MAX_IN_C then
          acc_steps_s <= acc_steps_s + 1;
        end if;

        if in_idx_s < MAX_IN_C then
          in_idx_s <= in_idx_s + 1;
        end if;
      end if;

      -- FIFO depth never exceeds effective depth (emulated small FIFO)
      assert fifo_count <= cfg_fifo_eff_s
        report "TB FAIL: fifo_count exceeded cfg_fifo_eff_s (fifo_count=" &
               integer'image(fifo_count) & " cfg_fifo_eff=" & integer'image(cfg_fifo_eff_s) & ")"
        severity failure;

      -- Pop when recon can accept and data present
      do_pop  := (recon_ce = '1') and (fifo_count > 0);
      -- Push when core produces digit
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
        out_pop_count_s <= pop_count_v;

        rd_next := rd_next + 1;
        if rd_next = FIFO_MAX_C then rd_next := 0; end if;

        count_next := count_next - 1;
      end if;

      if do_push then
        assert count_next < FIFO_MAX_C
          report "TB FAIL: FIFO overflow (push happened when full)"
          severity failure;

        assert push_count_v < cfg_out_digits_s
          report "TB FAIL: core produced too many digits for this run (push_count=" &
                 integer'image(push_count_v) & " cfg_out=" & integer'image(cfg_out_digits_s) & ")"
          severity failure;

        fifo_mem(wr_next) <= p_digit_out;

        push_log(push_count_v) := p_digit_out;
        push_count_v := push_count_v + 1;
        out_push_count_s <= push_count_v;

        wr_next := wr_next + 1;
        if wr_next = FIFO_MAX_C then wr_next := 0; end if;

        count_next := count_next + 1;
      end if;

      fifo_rd    <= rd_next;
      fifo_wr    <= wr_next;
      fifo_count <= count_next;
    end if;
  end process;

  --------------------------------------------------------------------
  -- Debug invariants monitor (strict once started)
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
      if started_s = '1' then

        acc_now := acc_steps_s;

        if acc_now < DELTA_C then
          exp_init := '1';
        else
          exp_init := '0';
        end if;

        assert dbg_init_mode = exp_init
          report "TB FAIL: dbg_init_mode mismatch: acc_steps=" & integer'image(acc_now) &
                 " dbg_init_mode=" & std_logic'image(dbg_init_mode) &
                 " expected=" & std_logic'image(exp_init)
          severity failure;

        -- On accepted steps, the digit-select path matters NOW
        if (core_ce = '1') and (in_valid = '1') then

          assert (not has_unknown_signed(dbg_v_hat))
            report "TB FAIL: dbg_v_hat contains U/X during accepted step"
            severity failure;

          assert (not has_unknown_signed(dbg_v_term))
            report "TB FAIL: dbg_v_term contains U/X during accepted step"
            severity failure;

          assert dbg_v_hat = v_to_vhat(dbg_v_term)
            report "TB FAIL: dbg_v_hat != v_to_vhat(dbg_v_term) during accepted step"
            severity failure;

          vh_scaled := vhat_to_scaled_int(dbg_v_hat);
          assert (vh_scaled >= -8) and (vh_scaled <= 7)
            report "TB FAIL: dbg_v_hat out of range: " & integer'image(vh_scaled)
            severity failure;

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

          if dbg_init_mode = '0' then
            assert (not has_unknown_sd(dbg_p_raw))
              report "TB FAIL: dbg_p_raw contains U/X during accepted post-init step"
              severity failure;

            assert is_valid_sd_digit(dbg_p_raw)
              report "TB FAIL: dbg_p_raw illegal during accepted post-init step"
              severity failure;
          end if;

        end if;

        if out_valid = '1' then
          assert (not has_unknown_sd(p_digit_out))
            report "TB FAIL: p_digit_out contains U/X when out_valid=1"
            severity failure;

          assert is_valid_sd_digit(p_digit_out)
            report "TB FAIL: p_digit_out illegal when out_valid=1"
            severity failure;

          assert dbg_init_mode = '0'
            report "TB FAIL: out_valid=1 while dbg_init_mode=1"
            severity failure;
        end if;

      end if;
    end if;
  end process;

  --------------------------------------------------------------------
  -- Stimulus: parameter sweep
  --------------------------------------------------------------------
  stim : process
    variable seed : integer := 12345;

    type int_vec_t is array (natural range <>) of integer;
    constant OUT_LIST : int_vec_t(0 to 3) := (16, 19, 24, 32);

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

    -- Convert scaled fixed (signed) to a canonical SD digit stream (0/+1 or 0/-1) MSDF fractional
    function frac_sd_digit(x_i : integer; digit_idx : integer) return sd_digit_t is
      variable mag    : integer;
      variable bitpos : integer;
      variable b      : integer;
      variable d      : sd_digit_t;
    begin
      if (digit_idx < 0) or (digit_idx >= MAX_IN_C) then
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

    procedure build_stream(val_scaled : integer; in_digits : integer; variable d : out digit_vec_t) is
      variable i : integer;
    begin
      for i in 0 to MAX_IN_C-1 loop
        if i < in_digits then
          d(i) := frac_sd_digit(val_scaled, i);
        else
          d(i) := SD_ZERO;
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

      recon_ce    <= '1';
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

    procedure run_one(
      out_digits  : integer;
      in_digits   : integer;
      fifo_eff    : integer;
      xv          : integer;
      yv          : integer;
      xstream     : digit_vec_t;
      ystream     : digit_vec_t;
      variable s  : inout integer
    ) is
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
      bnd_final := tail_bound_lsb(out_digits);

      -- Set run configuration (stable before reset-release)
      cfg_out_digits_s <= out_digits;
      cfg_in_digits_s  <= in_digits;
      cfg_fifo_eff_s   <= fifo_eff;

      -- Runtime sanity
      assert in_digits = out_digits + DELTA_C
        report "TB config error: expected IN=OUT+DELTA, got IN=" & integer'image(in_digits) &
               " OUT=" & integer'image(out_digits)
        severity failure;

      assert fifo_eff <= FIFO_MAX_C
        report "TB config error: fifo_eff exceeds FIFO_MAX"
        severity failure;

      do_reset;
      pulse_recon_start;

      cyc := 0;

      while recon_cnt < out_digits loop

        -- Core stall pattern (bursts + random)
        if core_burst0 > 0 then
          core_pat    := '0';
          core_burst0 := core_burst0 - 1;
        else
          s := next_seed(s);
          if (s mod 80) < 8 then
            core_burst0 := 4 + (s mod 10);
            core_pat    := '0';
          else
            s := next_seed(s);
            r10 := s mod 10;
            if r10 < 7 then core_pat := '1'; else core_pat := '0'; end if;
          end if;
        end if;

        -- Recon stall pattern (creates FIFO pressure)
        if recon_burst0 > 0 then
          recon_pat    := '0';
          recon_burst0 := recon_burst0 - 1;
        else
          s := next_seed(s);
          if (s mod 100) < 10 then
            recon_burst0 := 6 + (s mod 14);
            recon_pat    := '0';
          else
            s := next_seed(s);
            r10 := s mod 10;
            if r10 < 6 then recon_pat := '1'; else recon_pat := '0'; end if;
          end if;
        end if;

        want_step := (acc_steps_s < in_digits);

        -- Predict push/pop for backpressure decision
        will_push := (want_step and (core_pat = '1') and (acc_steps_s >= DELTA_C));
        will_pop  := ((recon_pat = '1') and (fifo_count > 0));

        fifo_after := fifo_count;
        if will_pop  then fifo_after := fifo_after - 1; end if;
        if will_push then fifo_after := fifo_after + 1; end if;

        if fifo_after <= fifo_eff then
          safe_core := core_pat;
        else
          safe_core := '0';
        end if;

        -- Drive pins on falling edge
        tick_fall;

        idx_now := in_idx_s;

        if idx_now < in_digits then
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
            report "TB FAIL: watchdog out_digits=" & integer'image(out_digits) &
                   " in_digits=" & integer'image(in_digits) &
                   " fifo_eff=" & integer'image(fifo_eff) &
                   " recon_cnt=" & integer'image(recon_cnt) &
                   " fifo_count=" & integer'image(fifo_count) &
                   " acc_steps=" & integer'image(acc_steps_s)
            severity failure;
        end if;

      end loop;

      out_i := to_integer(recon_w);

      -- End-of-run contract checks
      assert acc_steps_s = in_digits
        report "TB FAIL: acc_steps != expected  acc_steps=" & integer'image(acc_steps_s) &
               " expected=" & integer'image(in_digits)
        severity failure;

      assert out_push_count_s = out_digits
        report "TB FAIL: push_count != OUT  push_count=" & integer'image(out_push_count_s) &
               " OUT=" & integer'image(out_digits)
        severity failure;

      assert out_pop_count_s = out_digits
        report "TB FAIL: pop_count != OUT  pop_count=" & integer'image(out_pop_count_s) &
               " OUT=" & integer'image(out_digits)
        severity failure;

      assert abs_i(out_i - ref_i) <= bnd_final
        report "TB FAIL: value mismatch out_digits=" & integer'image(out_digits) &
               " fifo_eff=" & integer'image(fifo_eff) &
               " out=" & integer'image(out_i) &
               " ref=" & integer'image(ref_i) &
               " bound=" & integer'image(bnd_final)
        severity failure;

      report "PASS: OUT=" & integer'image(out_digits) &
             " IN=" & integer'image(in_digits) &
             " FIFOeff=" & integer'image(fifo_eff) &
             " out=" & integer'image(out_i) &
             " ref=" & integer'image(ref_i) &
             " bound=" & integer'image(bnd_final)
        severity note;
    end procedure;

    variable cfg_i   : integer;
    variable mode_i  : integer;
    variable case_i  : integer;

    variable out_d   : integer;
    variable in_d    : integer;

    variable fifo_eff : integer;

    variable xv : integer;
    variable yv : integer;

    variable xs : digit_vec_t;
    variable ys : digit_vec_t;

  begin
    report "========================================" severity note;
    report "STEP11 PARAM SWEEP REGRESSION START" severity note;
    report "OUT in {16,19,24,32}, IN=OUT+DELTA, FIFO small/medium" severity note;
    report "DELTA=" & integer'image(DELTA_C) severity note;
    report "========================================" severity note;

    recon_ce <= '1';
    core_ce  <= '1';

    for cfg_i in OUT_LIST'range loop
      out_d := OUT_LIST(cfg_i);
      in_d  := out_d + DELTA_C;

      for mode_i in 0 to 1 loop
        -- mode 0: small FIFO (tight)
        -- mode 1: medium FIFO (OUT+8)
        if mode_i = 0 then
          fifo_eff := out_d;
        else
          fifo_eff := out_d + 8;
        end if;

        report "---- CFG: OUT=" & integer'image(out_d) &
               " IN=" & integer'image(in_d) &
               " FIFOeff=" & integer'image(fifo_eff) & " ----"
          severity note;

        for case_i in 0 to CASES_PER_CFG-1 loop
          rand_frac_scaled(seed, xv);
          rand_frac_scaled(seed, yv);

          if (xv = 0) and (yv = 0) then
            xv := W_SCALE/2;
            yv := W_SCALE/4;
          end if;

          build_stream(xv, in_d, xs);
          build_stream(yv, in_d, ys);

          run_one(out_d, in_d, fifo_eff, xv, yv, xs, ys, seed);
        end loop;

      end loop;
    end loop;

    report "TB PASSED: STEP11 parameter sweep regression OK" severity note;
    wait;
  end process;

end architecture;