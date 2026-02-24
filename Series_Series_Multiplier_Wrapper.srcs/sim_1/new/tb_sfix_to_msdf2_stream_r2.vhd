library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;
use work.msdf_mul_pkg_r2_tb.all;

entity tb_sfix_to_msdf2_stream_r2 is
end entity;

architecture tb of tb_sfix_to_msdf2_stream_r2 is
  constant CLK_PERIOD : time := 10 ns;
  constant N_DIGITS_C : integer := 16;

  signal clk     : std_logic := '0';
  signal rst_n   : std_logic := '0';
  signal ce      : std_logic := '1';
  signal start   : std_logic := '0';
  signal advance : std_logic := '0';

  signal x_in      : w_fixed_t := (others => '0');
  signal digit_out : sd_digit_t;
  signal valid     : std_logic;
  signal done      : std_logic;
  signal busy      : std_logic;

  -- Mirror the DUT scaling/constants so we can:
  --   . compute an exact golden digit stream from the same recurrence
  --   . reconstruct value and check tail bound
  constant EXT_W : integer := W_TOTAL_BITS + 2;
  subtype  ext_s is signed(EXT_W-1 downto 0);

  function pow2_s(k : natural) return ext_s is
    variable v : ext_s := (others => '0');
  begin
    v(0) := '1';
    return shift_left(v, integer(k));
  end function;

  constant ONE_C  : ext_s := pow2_s(natural(W_FRAC_BITS));
  constant HALF_C : ext_s := pow2_s(natural(W_FRAC_BITS - 1));
  constant LSB_C  : ext_s := pow2_s(0);

  constant CLAMP_LO : ext_s := -ONE_C + LSB_C;
  constant CLAMP_HI : ext_s :=  ONE_C - LSB_C;

  function clamp_s(x, lo, hi : ext_s) return ext_s is
  begin
    if x < lo then return lo;
    elsif x > hi then return hi;
    else return x;
    end if;
  end function;

  -- PRNG for randomized stalls and randomized x inputs
  function next_seed(s : integer) return integer is
  begin
    return (s * 1103515245 + 12345) mod 2147483647;
  end function;

  -- Random x generation mostly inside the clamp range (does not strongly hit clamp)
  function seed_to_x(s : integer) return w_fixed_t is
    variable r   : integer;
    variable v   : integer;
    variable lim : integer;
  begin
    lim := (2**W_FRAC_BITS) - 128;
    if lim < 256 then lim := 256; end if;

    r := s mod (2*lim);
    v := r - lim;
    return to_signed(v, W_TOTAL_BITS);
  end function;

  function abs_s(x : signed) return signed is
  begin
    if x(x'high) = '1' then return -x;
    else return x;
    end if;
  end function;

begin
  clk <= not clk after CLK_PERIOD/2;

  dut : entity work.sfix_to_msdf2_stream_r2
    generic map ( N_DIGITS => N_DIGITS_C )
    port map (
      clk       => clk,
      rst_n     => rst_n,
      ce        => ce,
      start     => start,
      advance   => advance,
      x_in      => x_in,
      digit_out => digit_out,
      valid     => valid,
      done      => done,
      busy      => busy
    );

  stim : process
    -- Golden-model remainder (same scaling as DUT remainder)
    variable rem_g  : ext_s;
    variable x0_ext : ext_s;
    variable rem2   : ext_s;
    variable rem_n  : ext_s;
    variable d_exp  : integer;

    -- Accumulate produced digits into a binary "hat" integer:
    -- hat := Σ d_k · 2^(N_DIGITS-k)  (MSDF-first)
    -- Then map to W_FRAC_BITS domain and compare to clamped x0_ext.
    constant ACC_W : integer := W_TOTAL_BITS + N_DIGITS_C + 8;
    variable hat   : signed(ACC_W-1 downto 0);
    variable recon : signed(ACC_W-1 downto 0);
    variable xref  : signed(ACC_W-1 downto 0);
    variable diff  : signed(ACC_W-1 downto 0);
    variable allow : integer;

    variable seed  : integer := 1237;
    variable vcnt  : integer;
    variable got   : integer;

    procedure tick is
    begin
      wait until rising_edge(clk);
      wait for 1 ns;
    end procedure;

    procedure reset_dut is
    begin
      rst_n   <= '0';
      ce      <= '1';
      start   <= '0';
      advance <= '0';
      x_in    <= W_ZERO;
      tick; tick;
      rst_n <= '1';
      tick;
    end procedure;

    -- Golden recurrence step:
    --   rem2 = 2*rem
    --   digit selection via ±0.5
    --   rem := rem2 - digit*1.0
    procedure golden_step is
    begin
      rem2 := shift_left(rem_g, 1);
      if rem2 >= HALF_C then
        d_exp :=  1; rem_n := rem2 - ONE_C;
      elsif rem2 <= -HALF_C then
        d_exp := -1; rem_n := rem2 + ONE_C;
      else
        d_exp :=  0; rem_n := rem2;
      end if;
      rem_g := rem_n;
    end procedure;

    procedure run_case(xv : w_fixed_t; constant label_s : in string) is
      variable xin_e : ext_s;
      variable stall_mode : integer;

      variable ce_next  : std_logic;
      variable adv_next : std_logic;
      variable step_will_happen : boolean;
      variable last_step : boolean;
    begin
      -- Establish clamped reference input (this is what the DUT will represent)
      xin_e  := resize(xv, EXT_W);
      x0_ext := clamp_s(xin_e, CLAMP_LO, CLAMP_HI);
      rem_g  := x0_ext;

      hat  := (others => '0');
      vcnt := 0;

      -- Start RUN (TB assumes start is honored because ce=1)
      x_in  <= xv;
      start <= '1';
      advance <= '0';
      ce <= '1';
      tick;
      start <= '0';

      assert busy = '1'
        report "TB ERROR: busy not 1 after start, " & label_s
        severity error;

      -- Drive until N_DIGITS accepted steps have occurred
      while vcnt < N_DIGITS_C loop
        seed := next_seed(seed);
        stall_mode := seed mod 3;

        -- Randomize ce stalls
        if stall_mode = 1 then
          ce_next := '0';
        else
          ce_next := '1';
        end if;

        -- Randomize advance stalls
        if stall_mode = 2 then
          adv_next := '0';
        else
          seed := next_seed(seed);
          if (seed mod 3) = 0 then
            adv_next := '0';
          else
            adv_next := '1';
          end if;
        end if;

        ce      <= ce_next;
        advance <= adv_next;

        -- A digit step happens only when (ce=1 and advance=1) while in RUN.
        step_will_happen := (ce_next = '1') and (adv_next = '1');
        last_step := step_will_happen and (vcnt = N_DIGITS_C-1);

        tick;

        -- Pulse correctness
        if step_will_happen then
          assert valid = '1'
            report "TB ERROR: valid not 1 on expected step, " & label_s
            severity error;
        else
          assert valid = '0'
            report "TB ERROR: valid asserted without a step, " & label_s
            severity error;
        end if;

        if last_step then
          assert done = '1'
            report "TB ERROR: done not 1 on last digit, " & label_s
            severity error;
        else
          assert done = '0'
            report "TB ERROR: done asserted early/without last step, " & label_s
            severity error;
        end if;

        -- busy must remain high until the last accepted digit
        if (vcnt < N_DIGITS_C-1) then
          assert busy = '1'
            report "TB ERROR: busy dropped early, " & label_s
            severity error;
        end if;

        if step_will_happen then
          vcnt := vcnt + 1;

          -- Compute expected digit from golden recurrence
          golden_step;

          got := sd_to_integer(digit_out);
          assert got = d_exp
            report "TB ERROR: digit mismatch " & label_s &
                   " idx=" & integer'image(vcnt) &
                   " exp=" & integer'image(d_exp) &
                   " got=" & integer'image(got)
            severity error;

          -- Accumulate MSDF-first digits into hat
          hat := shift_left(hat, 1) + to_signed(got, ACC_W);

          if last_step then
            assert busy = '0'
              report "TB ERROR: busy not 0 after last digit, " & label_s
              severity error;
          end if;
        end if;
      end loop;

      -- Numeric meaning check: map hat into W_FRAC_BITS scaling and compare to clamped x0_ext.
      -- allow corresponds to the truncation tail magnitude after N_DIGITS.
      if W_FRAC_BITS >= N_DIGITS_C then
        recon := shift_left(hat, W_FRAC_BITS - N_DIGITS_C);
        allow := 2**(W_FRAC_BITS - N_DIGITS_C);
      else
        recon := shift_right(hat, N_DIGITS_C - W_FRAC_BITS);
        allow := 1;
      end if;

      xref := resize(signed(x0_ext), ACC_W);
      diff := abs_s(recon - xref);

      assert to_integer(resize(diff, 32)) <= allow
        report "TB ERROR: numeric meaning mismatch " & label_s &
               " x0_clamped=" & integer'image(to_integer(resize(xref, 32))) &
               " recon=" & integer'image(to_integer(resize(recon, 32))) &
               " allow=" & integer'image(allow)
        severity error;

      -- cleanup
      ce <= '1';
      advance <= '0';
      tick;
    end procedure;

  begin
    reset_dut;

    -- Directed sanity cases around 0 and ±0.5
    run_case(to_signed(0, W_TOTAL_BITS), "DIR_ZERO");
    run_case(to_signed( 2**(W_FRAC_BITS-1), W_TOTAL_BITS), "DIR_POS_HALF");
    run_case(to_signed(-2**(W_FRAC_BITS-1), W_TOTAL_BITS), "DIR_NEG_HALF");

    -- Restart mid-run test:
    -- This checks that asserting start during RUN does not also generate a digit pulse.
    reset_dut;

    x_in <= to_signed(100, W_TOTAL_BITS);
    start <= '1'; tick; start <= '0';

    ce <= '1';
    advance <= '1';
    tick; tick; tick;

    x_in <= to_signed(200, W_TOTAL_BITS);
    start <= '1'; tick; start <= '0';

    assert valid = '0'
      report "TB ERROR: valid must be 0 on restart cycle"
      severity error;

    run_case(to_signed(200, W_TOTAL_BITS), "RESTART_NEW_X");

    -- Randomized stall + randomized x cases
    reset_dut;
    for i in 1 to 250 loop
      seed := next_seed(seed);
      run_case(seed_to_x(seed), "RAND_" & integer'image(i));
    end loop;

    report "TB PASSED: sfix_to_msdf2_stream_r2 (stall-safe steps, digits + numeric meaning) OK"
      severity note;

    wait;
  end process;

end architecture;