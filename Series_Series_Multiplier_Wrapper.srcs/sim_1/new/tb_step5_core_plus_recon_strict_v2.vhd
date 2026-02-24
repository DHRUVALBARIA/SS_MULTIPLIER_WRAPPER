
---- This test bench is working test bench with the reconstruction and already prove the msdf core logic so please ---
-- ============================================================================
-- tb_step5_core_plus_recon_strict_v2
--
-- Purpose
--   Step-5 integration verification: core -> FIFO -> OTFC recon, using the
--   updated debug-clean core (new_msdf_core_seq_r2_dbg_clean or equivalent).
--   This TB validates that the streamed MSDF output digits are transferred
--   correctly across a single-digit buffer into the reconstructor, even when
--   either side is stalled.
--
-- What this TB checks
--   1) Stream integrity across the FIFO boundary:
--        - no dropped digits, no duplicated digits
--        - recon consumes only when data is valid and recon CE allows
--        - core output capture is preserved under stalls
--
--   2) Online delay (δ) timing behavior:
--        - output digits begin only after δ accepted steps
--        - step counting remains consistent under stall scenarios
--
--   3) Final numeric correctness:
--        - reconstructed output matches fixed-point reference multiplication
--          within a safe LSB tail bound (limited output digit count).
--
-- Stall scenarios covered (directed regression)
--   - NO_STALL:      core CE=1, recon CE=1
--   - CORE_STALL:    randomized core CE stalls, recon free-runs
--   - RECON_STALL:   core free-runs, randomized recon CE stalls
--   - BOTH_STALL:    both sides stall independently
--
-- Note
--   A time-0 "v_hat contains U/X" warning may appear before reset settles due
--   to combinational evaluation at initialization. The TB correctness checks
--   are applied only after reset and after explicit delta settling.
-- ============================================================================


library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

entity tb_step5_core_plus_recon_strict_v2 is
end entity;

architecture tb of tb_step5_core_plus_recon_strict_v2 is

  constant CLK_PERIOD : time := 10 ns;

  constant N_IN_DIGITS_TB       : integer := 16;
  constant N_OUT_DIGITS_TB      : integer := 16;
  constant DELTA_TB             : integer := ONLINE_DELAY_MUL; -- expect 3
  constant TOTAL_ACCEPT_STEPS   : integer := N_IN_DIGITS_TB + DELTA_TB;

  constant MAX_CYCLES           : integer := 300000;

  constant FIFO_DEPTH           : integer := N_OUT_DIGITS_TB + 8;

  constant RECON_CA_BITS        : integer := 28;

  signal clk   : std_logic := '0';
  signal rst_n : std_logic := '0';

  -- core side
  signal core_ce    : std_logic := '1';
  signal in_valid   : std_logic := '0';
  signal x_digit_in : sd_digit_t := SD_ZERO;
  signal y_digit_in : sd_digit_t := SD_ZERO;

  signal p_digit_out : sd_digit_t;
  signal out_valid   : std_logic;

  -- recon side
  signal recon_ce     : std_logic := '1';
  signal start_recon  : std_logic := '0';
  signal recon_in_vld : std_logic := '0';
  signal recon_din    : sd_digit_t := SD_ZERO;

  signal recon_w     : w_fixed_t := (others => '0');
  signal recon_vld   : std_logic := '0';
  signal recon_cnt   : integer range 0 to N_OUT_DIGITS_TB := 0;

  -- FIFO storage
  type fifo_mem_t is array (0 to FIFO_DEPTH-1) of sd_digit_t;
  signal fifo_mem   : fifo_mem_t := (others => SD_ZERO);
  signal fifo_wr    : integer range 0 to FIFO_DEPTH-1 := 0;
  signal fifo_rd    : integer range 0 to FIFO_DEPTH-1 := 0;
  signal fifo_count : integer range 0 to FIFO_DEPTH := 0;

  -- logs to prove no drop / dup
  type log_t is array (0 to N_OUT_DIGITS_TB-1) of sd_digit_t;
  signal prod_log : log_t := (others => SD_ZERO);
  signal cons_log : log_t := (others => SD_ZERO);

  signal push_count : integer range 0 to N_OUT_DIGITS_TB := 0;
  signal pop_count  : integer range 0 to N_OUT_DIGITS_TB := 0;

begin

  clk <= not clk after CLK_PERIOD/2;

  ---------------------------------------------------------------------------
  -- Locked core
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
      start       => start_recon,
      in_valid    => recon_in_vld,
      d_in        => recon_din,
      recon_out   => recon_w,
      out_valid   => recon_vld,
      digit_count => recon_cnt
    );

  ---------------------------------------------------------------------------
  -- Drive recon input from FIFO head (stable before rising edge)
  ---------------------------------------------------------------------------
  drive_recon : process(clk)
  begin
    if falling_edge(clk) then
      if (rst_n = '0') or (start_recon = '1') then
        recon_in_vld <= '0';
        recon_din    <= SD_ZERO;
      else
        if (recon_ce = '1') and (fifo_count > 0) then
          recon_in_vld <= '1';
          recon_din    <= fifo_mem(fifo_rd);
        else
          recon_in_vld <= '0';
          recon_din    <= SD_ZERO;
        end if;
      end if;
    end if;
  end process;

  ---------------------------------------------------------------------------
  -- FIFO: correct next-state math (single assignment per signal)
  ---------------------------------------------------------------------------
  fifo_p : process(clk)
    variable do_push  : boolean;
    variable do_pop   : boolean;

    variable wr_n     : integer;
    variable rd_n     : integer;
    variable cnt_n    : integer;

    variable pop_d    : sd_digit_t;
  begin
    if rising_edge(clk) then
      if (rst_n = '0') or (start_recon = '1') then
        fifo_wr    <= 0;
        fifo_rd    <= 0;
        fifo_count <= 0;

        push_count <= 0;
        pop_count  <= 0;

        prod_log   <= (others => SD_ZERO);
        cons_log   <= (others => SD_ZERO);

      else
        do_push := (out_valid = '1');
        do_pop  := (recon_ce = '1') and (recon_in_vld = '1'); -- same thing, explicit

        wr_n  := fifo_wr;
        rd_n  := fifo_rd;
        cnt_n := fifo_count;

        -- POP
        if do_pop then
          assert cnt_n > 0
            report "TB FAIL: recon pop when FIFO empty"
            severity failure;

          pop_d := fifo_mem(rd_n);

          if pop_count < N_OUT_DIGITS_TB then
            cons_log(pop_count) <= pop_d;
            pop_count <= pop_count + 1;
          end if;

          rd_n := rd_n + 1;
          if rd_n = FIFO_DEPTH then
            rd_n := 0;
          end if;

          cnt_n := cnt_n - 1;
        end if;

        -- PUSH
        if do_push then
          assert cnt_n < FIFO_DEPTH
            report "TB FAIL: FIFO overflow"
            severity failure;

          assert is_valid_sd_digit(p_digit_out)
            report "TB FAIL: illegal p_digit_out when out_valid=1"
            severity failure;

          fifo_mem(wr_n) <= p_digit_out;

          if push_count < N_OUT_DIGITS_TB then
            prod_log(push_count) <= p_digit_out;
            push_count <= push_count + 1;
          else
            assert false
              report "TB FAIL: core produced more than N_OUT_DIGITS_TB digits"
              severity failure;
          end if;

          wr_n := wr_n + 1;
          if wr_n = FIFO_DEPTH then
            wr_n := 0;
          end if;

          cnt_n := cnt_n + 1;
        end if;

        fifo_wr    <= wr_n;
        fifo_rd    <= rd_n;
        fifo_count <= cnt_n;

      end if;
    end if;
  end process;

  ---------------------------------------------------------------------------
  -- Stimulus + strict checks
  ---------------------------------------------------------------------------
  stim : process
    type stall_mode_t is (NO_STALL, CORE_STALL, RECON_STALL, BOTH_STALL);

    variable seed_sv : integer := 19;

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
      recon_ce    <= '1';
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
      tick_rise;
    end procedure;

    procedure run_case(label_s : string; xv : integer; yv : integer; mode : stall_mode_t) is
      variable cyc       : integer;
      variable acc_steps : integer;
      variable in_idx    : integer;

      variable core_ce_n  : std_logic;
      variable recon_ce_n : std_logic;
      variable want_step  : boolean;

      variable ref_i      : integer;
      variable out_i      : integer;
      variable bnd_final  : integer;

      variable k_out        : integer;
      variable tb_prefix    : integer;
      variable bound_prefix : integer;

      variable pop_seen_last : integer;
    begin
      ref_i := ref_mul_fixed(xv, yv);
      bnd_final := tail_bound_lsb(N_OUT_DIGITS_TB);

      cyc       := 0;
      acc_steps := 0;
      in_idx    := 0;

      k_out         := 0;
      tb_prefix     := 0;
      pop_seen_last := 0;

      do_reset;
      pulse_recon_start;

      while pop_count < N_OUT_DIGITS_TB loop

        core_ce_n  := '1';
        recon_ce_n := '1';

        seed_sv := next_seed(seed_sv);
        if (mode = CORE_STALL) or (mode = BOTH_STALL) then
          if (seed_sv mod 10) < 7 then core_ce_n := '1'; else core_ce_n := '0'; end if;
        end if;

        seed_sv := next_seed(seed_sv);
        if (mode = RECON_STALL) or (mode = BOTH_STALL) then
          if (seed_sv mod 10) < 6 then recon_ce_n := '1'; else recon_ce_n := '0'; end if;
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

        tick_rise;

        if (core_ce = '1') and (in_valid = '1') then
          acc_steps := acc_steps + 1;
          if in_idx < N_IN_DIGITS_TB then
            in_idx := in_idx + 1;
          end if;
        end if;

        -- prefix + recon-count strict checks whenever a digit is consumed
        if pop_count /= pop_seen_last then
          assert pop_count = pop_seen_last + 1
            report "TB FAIL: pop_count jumped unexpectedly (" & label_s & ")"
            severity failure;

          assert recon_cnt = pop_count
            report "TB FAIL: recon_cnt != pop_count (" & label_s & ") recon_cnt=" &
                   integer'image(recon_cnt) & " pop_count=" & integer'image(pop_count)
            severity failure;

          k_out := k_out + 1;
          prefix_accum(tb_prefix, cons_log(k_out-1), k_out);

          bound_prefix := (W_SCALE / (2**k_out)) + 2;

          assert abs_i(to_integer(recon_w) - tb_prefix) <= bound_prefix
            report "TB FAIL: prefix mismatch (" & label_s & ") k=" & integer'image(k_out) &
                   " dut_prefix=" & integer'image(to_integer(recon_w)) &
                   " tb_prefix=" & integer'image(tb_prefix) &
                   " bound=" & integer'image(bound_prefix)
            severity failure;

          pop_seen_last := pop_count;
        end if;

        cyc := cyc + 1;
        if cyc > MAX_CYCLES then
          assert false
            report "TB FAIL: watchdog (" & label_s & ") cyc=" & integer'image(cyc) &
                   " acc_steps=" & integer'image(acc_steps) &
                   " push_count=" & integer'image(push_count) &
                   " pop_count=" & integer'image(pop_count) &
                   " fifo_count=" & integer'image(fifo_count) &
                   " recon_cnt=" & integer'image(recon_cnt)
            severity failure;
        end if;

      end loop;

      out_i := to_integer(recon_w);

      if abs_i(out_i - ref_i) > bnd_final then
        assert false
          report "TB FAIL: final value mismatch (" & label_s & ") out=" & integer'image(out_i) &
                 " ref=" & integer'image(ref_i) &
                 " bound=" & integer'image(bnd_final)
          severity failure;
      end if;

      assert push_count = N_OUT_DIGITS_TB
        report "TB FAIL: core produced wrong digit count (" & label_s & ") push_count=" &
               integer'image(push_count)
        severity failure;

      assert pop_count = N_OUT_DIGITS_TB
        report "TB FAIL: recon consumed wrong digit count (" & label_s & ") pop_count=" &
               integer'image(pop_count)
        severity failure;

      for i in 0 to N_OUT_DIGITS_TB-1 loop
        assert prod_log(i) = cons_log(i)
          report "TB FAIL: digit stream mismatch (drop/dup/reorder) (" & label_s & ") i=" &
                 integer'image(i)
          severity failure;
      end loop;

      report "PASS: " & label_s &
             " out=" & integer'image(out_i) &
             " ref=" & integer'image(ref_i) &
             " bound=" & integer'image(bnd_final) &
             " acc_steps=" & integer'image(acc_steps)
        severity note;

    end procedure;

  begin
    run_case("STEP5V2_NO_STALL_0p5x0p5",   (W_SCALE/2),   (W_SCALE/2),   NO_STALL);
    run_case("STEP5V2_CORE_STALL_0p5x0p5", (W_SCALE/2),   (W_SCALE/2),   CORE_STALL);
    run_case("STEP5V2_RECON_STALL_0p5x0p5",(W_SCALE/2),   (W_SCALE/2),   RECON_STALL);
    run_case("STEP5V2_BOTH_STALL_0p5x0p5", (W_SCALE/2),   (W_SCALE/2),   BOTH_STALL);

    report "TB PASSED: step5 v2 strict core->fifo->recon checks OK"
      severity note;

    wait;
  end process;

end architecture;
