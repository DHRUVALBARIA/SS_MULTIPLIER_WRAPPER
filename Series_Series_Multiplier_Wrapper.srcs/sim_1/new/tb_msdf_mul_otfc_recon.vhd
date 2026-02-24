-- ============================================================================
-- tb_msdf_mul_otfc_recon_r2
--
-- Testbench objective
--   Verify the *on-the-fly (OTFC) reconstructor* for an MSDF radix-2 signed-digit
--   stream (digits d_k ∈ {-1,0,+1}, MSDF-first, fractional).
--
--   The DUT implements the standard MSDF prefix recurrence:
--     hat_n = 2*hat_{n-1} + d_n
--     len_n = len_{n-1} + 1
--   and reports a fixed-point reconstruction (scaled by 2^W_FRAC_BITS):
--     recon_out = hat_n * 2^(W_FRAC_BITS - len_n)
--
-- What this TB proves (functional contract)
--   . start behavior: start='1' clears hat/len/recon and must NOT assert out_valid.
--   . acceptance behavior: a digit is accepted only when (ce='1' and in_valid='1').
--   . pulse behavior: out_valid is a true 1-cycle pulse (never “sticks”).
--   . correctness vs golden model: recon_out and digit_count match the TB model
--     on every cycle for which the contract says they should update.
--   . ce gating: when ce='0', state must hold and out_valid must remain '0'.
--   . saturation: once len reaches MAX_DIGITS, further digits are ignored
--     (no count increase and no out_valid pulses).
--
-- Coverage strategy
--   . Directed vectors validate known MSDF fractional patterns:
--       +0.5 -> [+1,0,0,...],  -0.5 -> [-1,0,0,...],  0.25 -> [0,+1,0,...]
--   . Mid-stream restart checks that start cleanly resets without creating a pulse.
--   . Random gating stress tests ce/in_valid/start sequencing over many cycles.
--   . A second “saturation” DUT instance uses small MAX_DIGITS to force saturation.
--
-- Notes for thesis/reporting
--   This TB validates the *digital contract* and *bit-accurate implementation*
--   of the reconstructor under stalls and restarts. It does not prove absence of
--   arithmetic overflow for all parameterizations (CA_BITS sizing is a design-time
--   responsibility, and extreme streams can overflow hat_r).
-- ============================================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;
use work.msdf_mul_pkg_r2_tb.all;

entity tb_msdf_mul_otfc_recon_r2 is
end entity;

architecture tb of tb_msdf_mul_otfc_recon_r2 is

    constant CLK_PERIOD : time := 10 ns;

    constant CA_BITS_TB    : integer := 28;
    constant MAX_DIGITS_TB : integer := 32;

    constant CA_BITS_SAT    : integer := 16;
    constant MAX_DIGITS_SAT : integer := 8;

    signal clk   : std_logic := '0';
    signal rst_n : std_logic := '0';

    -- DUT main
    signal ce_m        : std_logic := '1';
    signal start_m     : std_logic := '0';
    signal in_valid_m  : std_logic := '0';
    signal d_in_m      : sd_digit_t := SD_ZERO;
    signal recon_m     : w_fixed_t;
    signal vld_m       : std_logic;
    signal cnt_m       : integer range 0 to MAX_DIGITS_TB;

    -- DUT saturation
    signal ce_s        : std_logic := '1';
    signal start_s     : std_logic := '0';
    signal in_valid_s  : std_logic := '0';
    signal d_in_s      : sd_digit_t := SD_ZERO;
    signal recon_s     : w_fixed_t;
    signal vld_s       : std_logic;
    signal cnt_s       : integer range 0 to MAX_DIGITS_SAT;

    function next_seed(s : integer) return integer is
    begin
        return (s * 17 + 5) mod 65521;
    end function;

    function seed_to_digit(s : integer) return sd_digit_t is
        variable r : integer;
    begin
        r := s mod 3;              -- 0,1,2
        return to_sd_digit(r - 1); -- -1,0,+1  (TB-only helper)
    end function;

    -- TB-side reference implementation of DUT's scaling rule:
    -- recon = (hat / 2^len) * 2^W_FRAC_BITS = hat * 2^(W_FRAC_BITS - len)
    function hat_to_w_fixed_tb(hat : signed; len : integer; ca_bits : integer) return w_fixed_t is
        variable scaled : signed(ca_bits-1 downto 0);
        variable sh     : integer;
    begin
        if len <= 0 then
            return (others => '0');
        end if;

        if len <= W_FRAC_BITS then
            sh := W_FRAC_BITS - len;
            scaled := shift_left(resize(hat, ca_bits), sh);
        else
            sh := len - W_FRAC_BITS;
            scaled := shift_right(resize(hat, ca_bits), sh);
        end if;

        return resize(scaled, W_TOTAL_BITS);
    end function;

begin

    clk <= not clk after CLK_PERIOD/2;

    dut_main : entity work.msdf_mul_otfc_recon_r2
        generic map (
            CA_BITS    => CA_BITS_TB,
            MAX_DIGITS => MAX_DIGITS_TB
        )
        port map (
            clk         => clk,
            rst_n       => rst_n,
            ce          => ce_m,
            start       => start_m,
            in_valid    => in_valid_m,
            d_in        => d_in_m,
            recon_out   => recon_m,
            out_valid   => vld_m,
            digit_count => cnt_m
        );

    dut_sat : entity work.msdf_mul_otfc_recon_r2
        generic map (
            CA_BITS    => CA_BITS_SAT,
            MAX_DIGITS => MAX_DIGITS_SAT
        )
        port map (
            clk         => clk,
            rst_n       => rst_n,
            ce          => ce_s,
            start       => start_s,
            in_valid    => in_valid_s,
            d_in        => d_in_s,
            recon_out   => recon_s,
            out_valid   => vld_s,
            digit_count => cnt_s
        );

    stim : process
        variable hat_ref_m   : signed(CA_BITS_TB-1 downto 0) := (others => '0');
        variable len_ref_m   : integer := 0;
        variable recon_ref_m : w_fixed_t := (others => '0');

        variable hat_ref_s   : signed(CA_BITS_SAT-1 downto 0) := (others => '0');
        variable len_ref_s   : integer := 0;
        variable recon_ref_s : w_fixed_t := (others => '0');

        variable seed : integer := 11;

        procedure tick_one is
        begin
            wait until rising_edge(clk);
            wait for 1 ns;
        end procedure;

        procedure do_reset is
        begin
            rst_n <= '0';

            ce_m <= '1'; start_m <= '0'; in_valid_m <= '0'; d_in_m <= SD_ZERO;
            ce_s <= '1'; start_s <= '0'; in_valid_s <= '0'; d_in_s <= SD_ZERO;

            tick_one;
            tick_one;

            rst_n <= '1';
            tick_one;

            hat_ref_m := (others => '0');
            len_ref_m := 0;
            recon_ref_m := (others => '0');

            hat_ref_s := (others => '0');
            len_ref_s := 0;
            recon_ref_s := (others => '0');
        end procedure;

        procedure apply_cycle_main(
            constant ce_v    : in std_logic;
            constant start_v : in std_logic;
            constant vld_v   : in std_logic;
            constant d_v     : in sd_digit_t
        ) is
            variable vld_exp : std_logic := '0';
            variable hat_n   : signed(CA_BITS_TB-1 downto 0);
            variable len_n   : integer;
            variable recon_n : w_fixed_t;
            variable di      : integer;
        begin
            ce_m       <= ce_v;
            start_m    <= start_v;
            in_valid_m <= vld_v;
            d_in_m     <= d_v;

            hat_n   := hat_ref_m;
            len_n   := len_ref_m;
            recon_n := recon_ref_m;
            vld_exp := '0';

            if ce_v = '1' then
                if start_v = '1' then
                    hat_n   := (others => '0');
                    len_n   := 0;
                    recon_n := (others => '0');
                    vld_exp := '0';
                elsif vld_v = '1' then
                    if len_ref_m < MAX_DIGITS_TB then
                        di    := sd_to_integer_checked(d_v);
                        hat_n := shift_left(hat_ref_m, 1) + to_signed(di, CA_BITS_TB);
                        len_n := len_ref_m + 1;
                        recon_n := hat_to_w_fixed_tb(hat_n, len_n, CA_BITS_TB);
                        vld_exp := '1';
                    end if;
                end if;
            end if;

            tick_one;

            assert vld_m = vld_exp
                report "TB ERROR(main): out_valid mismatch"
                severity failure;

            assert cnt_m = len_n
                report "TB ERROR(main): digit_count mismatch exp=" & integer'image(len_n) &
                       " got=" & integer'image(cnt_m)
                severity failure;

            assert recon_m = recon_n
                report "TB ERROR(main): recon_out mismatch exp=" & integer'image(to_integer(recon_n)) &
                       " got=" & integer'image(to_integer(recon_m))
                severity failure;

            hat_ref_m := hat_n;
            len_ref_m := len_n;
            recon_ref_m := recon_n;
        end procedure;

        procedure apply_cycle_sat(
            constant ce_v    : in std_logic;
            constant start_v : in std_logic;
            constant vld_v   : in std_logic;
            constant d_v     : in sd_digit_t
        ) is
            variable vld_exp : std_logic := '0';
            variable hat_n   : signed(CA_BITS_SAT-1 downto 0);
            variable len_n   : integer;
            variable recon_n : w_fixed_t;
            variable di      : integer;
        begin
            ce_s       <= ce_v;
            start_s    <= start_v;
            in_valid_s <= vld_v;
            d_in_s     <= d_v;

            hat_n   := hat_ref_s;
            len_n   := len_ref_s;
            recon_n := recon_ref_s;
            vld_exp := '0';

            if ce_v = '1' then
                if start_v = '1' then
                    hat_n   := (others => '0');
                    len_n   := 0;
                    recon_n := (others => '0');
                    vld_exp := '0';
                elsif vld_v = '1' then
                    if len_ref_s < MAX_DIGITS_SAT then
                        di    := sd_to_integer_checked(d_v);
                        hat_n := shift_left(hat_ref_s, 1) + to_signed(di, CA_BITS_SAT);
                        len_n := len_ref_s + 1;
                        recon_n := hat_to_w_fixed_tb(hat_n, len_n, CA_BITS_SAT);
                        vld_exp := '1';
                    end if;
                end if;
            end if;

            tick_one;

            assert vld_s = vld_exp
                report "TB ERROR(sat): out_valid mismatch"
                severity failure;

            assert cnt_s = len_n
                report "TB ERROR(sat): digit_count mismatch exp=" & integer'image(len_n) &
                       " got=" & integer'image(cnt_s)
                severity failure;

            assert recon_s = recon_n
                report "TB ERROR(sat): recon_out mismatch exp=" & integer'image(to_integer(recon_n)) &
                       " got=" & integer'image(to_integer(recon_s))
                severity failure;

            hat_ref_s := hat_n;
            len_ref_s := len_n;
            recon_ref_s := recon_n;
        end procedure;

    begin
        do_reset;

        -- +0.5 => [+1,0,0,...]
        apply_cycle_main('1','1','0', SD_ZERO);
        apply_cycle_main('1','0','1', SD_POS1);
        assert to_integer(recon_m) = (W_SCALE/2)
            report "TB ERROR(main): +0.5 recon wrong"
            severity failure;

        -- -0.5 => [-1,0,0,...]
        apply_cycle_main('1','1','0', SD_ZERO);
        apply_cycle_main('1','0','1', SD_NEG1);
        assert to_integer(recon_m) = -(W_SCALE/2)
            report "TB ERROR(main): -0.5 recon wrong"
            severity failure;

        -- 0.25 => [0,+1,0,...]
        apply_cycle_main('1','1','0', SD_ZERO);
        apply_cycle_main('1','0','1', SD_ZERO);
        apply_cycle_main('1','0','1', SD_POS1);
        assert to_integer(recon_m) = (W_SCALE/4)
            report "TB ERROR(main): 0.25 recon wrong"
            severity failure;

        -- Restart mid-stream: start clears without out_valid
        apply_cycle_main('1','1','0', SD_ZERO);
        apply_cycle_main('1','0','1', SD_POS1);
        apply_cycle_main('1','0','1', SD_POS1);
        apply_cycle_main('1','1','0', SD_ZERO);
        assert cnt_m = 0 and to_integer(recon_m) = 0
            report "TB ERROR(main): restart did not clear state"
            severity failure;

        -- Random gating stress
        for i in 1 to 4000 loop
            seed := next_seed(seed);

            if (seed mod 9) = 0 then
                apply_cycle_main('0','0','1', seed_to_digit(seed)); -- ce=0 => must hold
            else
                seed := next_seed(seed);
                if (seed mod 101) = 7 then
                    apply_cycle_main('1','1','0', SD_ZERO);  -- restart
                else
                    seed := next_seed(seed);
                    if (seed mod 5) = 0 then
                        apply_cycle_main('1','0','0', seed_to_digit(seed)); -- no accept
                    else
                        apply_cycle_main('1','0','1', seed_to_digit(seed)); -- accept
                    end if;
                end if;
            end if;
        end loop;

        -- Saturation instance: MAX_DIGITS_SAT = 8
        apply_cycle_sat('1','1','0', SD_ZERO);
        for k in 1 to 12 loop
            seed := next_seed(seed);
            apply_cycle_sat('1','0','1', seed_to_digit(seed));
        end loop;

        assert cnt_s = MAX_DIGITS_SAT
            report "TB ERROR(sat): did not saturate digit_count"
            severity failure;

        report "TB PASSED: msdf_mul_otfc_recon_r2 (recon + start-clear + gating + saturation) OK"
            severity note;

        wait;
    end process;

end architecture;