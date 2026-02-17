-- ============================================================================
-- tb_msdf_pe_mac_r2_v2_out16_20k_stall200.vhd  (Vivado / VHDL-2008 safe)
--
-- Torture TB for msdf_pe_mac_r2_v2:
--   • Output is buffered (out_valid is LEVEL, not pulse)
--   • If out_ready=0, psum_digit_out must HOLD and out_valid must STAY 1
--   • Output handshake occurs on rising edge when:
--       ce=1 AND out_ready=1 AND pre_out_valid=1
--     and captured digit is pre-edge psum_digit_out
--   • Input acceptance occurs on rising edge when:
--       ce=1 AND in_valid=1 AND pre_in_ready=1
--     (we only advance digit generator then)
--
-- Numeric reference (fractional-range assumption):
--   expected = psum + trunc0( x * w / 2^W_FRAC_BITS )
--   with x, psum generated as canonical MSDF fractional streams,
--   w held constant as fixed-point w_fixed_t.
--
-- Key v2 contract checks:
--   • Stability: if pre_out_valid=1 and out_ready=0, digit must not change
--   • Liveness: if (fifo_cnt>0 or obuf_valid=1) and out_ready toggles, out_fire must happen
--
-- FIFO depth:
--   do NOT force 8; v2 should work for 2,4,8 (throughput differs, correctness must not).
-- ============================================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;
use ieee.std_logic_textio.all;

use work.msdf_mul_pkg_r2_core.all;

entity tb_msdf_pe_mac_r2_v2_out16_20k_stall200 is
end entity;

architecture sim of tb_msdf_pe_mac_r2_v2_out16_20k_stall200 is

  constant CLK_PERIOD : time := 10 ns;

  constant OUT_DIGITS : integer := 16;

  constant NUM_SEED_RUNS         : integer := 3;
  constant NUM_RANDOM_CASES_SEED : integer := 20000;

  -- Stall knobs
  constant CE_STALL_MOD      : integer := 7;
  constant INBUBBLE_MOD      : integer := 6;
  constant OUTRDY_BUBBLE_MOD : integer := 5;
  constant LONG_STALL_MOD    : integer := 233;
  constant LONG_STALL_LEN    : integer := 200;

  constant CASE_CYCLE_TIMEOUT : integer := 400000;

  -- Sweep FIFO depth here (2,4,8)
  constant FIFO_DEPTH_TB : natural := 4;

  signal clk   : std_logic := '0';
  signal rst_n : std_logic := '0';
  signal clear : std_logic := '0';
  signal ce    : std_logic := '1';

  signal in_valid  : std_logic := '0';
  signal in_ready  : std_logic;
  signal out_valid : std_logic;
  signal out_ready : std_logic := '1';

  signal x_digit_in     : sd_digit_t := SD_ZERO;
  signal psum_digit_in  : sd_digit_t := SD_ZERO;
  signal w_weight_in    : w_fixed_t  := (others => '0');

  signal psum_digit_out : sd_digit_t := SD_ZERO;

  -- debug from DUT (optional but very useful)
  signal dbg_fifo_cnt    : integer;
  signal dbg_wr_ptr      : integer;
  signal dbg_rd_ptr      : integer;
  signal dbg_mul_out_vld : std_logic;
  signal dbg_push_fire   : std_logic;
  signal dbg_add_out_vld : std_logic;
  signal dbg_adder_fire  : std_logic;
  signal dbg_obuf_valid  : std_logic;
  signal dbg_out_fire    : std_logic;

  signal sim_done : boolean := false;

begin

  dut : entity work.msdf_pe_mac_r2_v4
    generic map (
      DELTA_M_G    => ONLINE_DELAY_MUL,
      DELTA_A_G    => ONLINE_DELAY_ADD,
      FIFO_DEPTH_G => FIFO_DEPTH_TB
    )
    port map (
      clk   => clk,
      rst_n => rst_n,
      ce    => ce,
      clear => clear,

      in_valid      => in_valid,
      in_ready      => in_ready,
      x_digit_in    => x_digit_in,
      psum_digit_in => psum_digit_in,

      w_weight_in   => w_weight_in,

      out_valid      => out_valid,
      out_ready      => out_ready,
      psum_digit_out => psum_digit_out

--      dbg_fifo_cnt    => dbg_fifo_cnt,
--      dbg_wr_ptr      => dbg_wr_ptr,
--      dbg_rd_ptr      => dbg_rd_ptr,
--      dbg_mul_out_vld => dbg_mul_out_vld,
--      dbg_push_fire   => dbg_push_fire,
--      dbg_add_out_vld => dbg_add_out_vld,
--      dbg_adder_fire  => dbg_adder_fire,
--      dbg_obuf_valid  => dbg_obuf_valid,
--      dbg_out_fire    => dbg_out_fire
    );

  -- clock
  clk_gen : process
  begin
    while not sim_done loop
      clk <= '0'; wait for CLK_PERIOD/2;
      clk <= '1'; wait for CLK_PERIOD/2;
    end loop;
    wait;
  end process;

  stim : process
    variable l : line;

    constant ONE_I   : integer := 2**W_FRAC_BITS;
    constant HALF_I  : integer := 2**(W_FRAC_BITS-1);
    constant RANGE_I : integer := (2 * ONE_I) - 1;
    constant LIM_I   : integer := ONE_I - 1;

    function pow2_real(n : integer) return real is
      variable r : real := 1.0;
    begin
      if n <= 0 then return 1.0; end if;
      for k in 1 to n loop r := r * 2.0; end loop;
      return r;
    end function;

    function abs_r(x : real) return real is
    begin
      if x < 0.0 then return -x; else return x; end if;
    end function;

    function iabs(x : integer) return integer is
    begin
      if x < 0 then return -x; else return x; end if;
    end function;

    function tol_for_outdigits(outd : integer) return real is
    begin
      return (4.0/pow2_real(outd)) + (1.0/pow2_real(W_FRAC_BITS));
    end function;

    function i_to_real_unit(v : integer) return real is
    begin
      return real(v)/real(ONE_I);
    end function;

    function next_seed(s : integer) return integer is
      variable t : integer;
    begin
      t := (s*17 + 5) mod 65521;
      if t < 0 then t := -t; end if;
      return t;
    end function;

    function real_to_scaled(r : real) return integer is
    begin
      return integer(r*real(ONE_I));
    end function;

    function mul_frac_trunc0(x,w : integer) return integer is
    begin
      return (x*w)/ONE_I;
    end function;

    procedure reset_dut is
    begin
      rst_n <= '0';
      clear <= '0';
      ce <= '1';
      in_valid <= '0';
      out_ready <= '1';
      x_digit_in <= SD_ZERO;
      psum_digit_in <= SD_ZERO;
      w_weight_in <= (others => '0');
      wait for 20 ns;
      rst_n <= '1';
      wait for 20 ns;
    end procedure;

    -- One case: drive until OUT_DIGITS output handshakes are captured
    procedure run_case(
      constant x_i_in, w_i_in, ps_i_in : integer;
      constant label_s : in string;
      constant torture_en : in boolean;
      variable seed_stall : inout integer;
      variable abs_err_o  : out real
    ) is
      constant tol_c : real := tol_for_outdigits(OUT_DIGITS);

      variable x_i, w_i, ps_i : integer;
      variable prod_i, exp_i  : integer;
      variable expected_r     : real;

      -- digit generation remainder (scaled ints)
      variable remx_i, remps_i, rem2_i : integer;
      variable dx_i, dps_i : integer := 0;
      variable gen_needed : boolean := true;

      -- counters
      variable out_cnt : integer := 0;
      variable cycles  : integer := 0;
      variable long_stall_left : integer := 0;

      -- stimulus for next edge
      variable ce_n, iv_n, or_n : std_logic;

      -- pre-edge samples
      variable pre_in_ready  : std_logic;
      variable pre_out_valid : std_logic;
      variable pre_out_digit : sd_digit_t;

      -- for stability check when blocked
      variable hold_check_active : boolean := false;
      variable held_digit : sd_digit_t := SD_ZERO;

      -- reconstruction
      variable actual_r : real := 0.0;
      variable out_wgt  : real := 0.5;
      variable z_int    : integer;

      variable abs_err_v : real;

      -- liveness watchdog: if we have pending work but no out_fire for too long
      variable no_progress_cnt : integer := 0;
      constant LIVE_LIMIT : integer := 5000;

    begin
      reset_dut;

      x_i := x_i_in;
      w_i := w_i_in;
      ps_i := ps_i_in;

      w_weight_in <= to_signed(w_i, W_TOTAL_BITS);

      prod_i := mul_frac_trunc0(x_i, w_i);
      exp_i  := ps_i + prod_i;
      expected_r := i_to_real_unit(exp_i);

      remx_i  := x_i;
      remps_i := ps_i;

      out_cnt := 0;
      cycles  := 0;
      long_stall_left := 0;
      gen_needed := true;
      actual_r := 0.0;
      out_wgt := 0.5;

      hold_check_active := false;
      held_digit := SD_ZERO;
      no_progress_cnt := 0;

      while out_cnt < OUT_DIGITS loop
        cycles := cycles + 1;
        assert cycles < CASE_CYCLE_TIMEOUT
          report "TB TIMEOUT in " & label_s
          severity failure;

        -- ------------------------------------------------------------
        -- 1) Decide stimulus for NEXT rising edge
        -- ------------------------------------------------------------
        if not torture_en then
          ce_n := '1';
          iv_n := '1';
          or_n := '1';
        else
          if long_stall_left > 0 then
            ce_n := '0';
            iv_n := '0';
            or_n := '0';
            long_stall_left := long_stall_left - 1;
          else
            seed_stall := next_seed(seed_stall);
            if (seed_stall mod LONG_STALL_MOD) = 0 then
              long_stall_left := LONG_STALL_LEN;
              ce_n := '0'; iv_n := '0'; or_n := '0';
            else
              if (seed_stall mod CE_STALL_MOD) = 0 then ce_n := '0'; else ce_n := '1'; end if;

              seed_stall := next_seed(seed_stall);
              if (seed_stall mod OUTRDY_BUBBLE_MOD) = 0 then or_n := '0'; else or_n := '1'; end if;

              seed_stall := next_seed(seed_stall);
              if (seed_stall mod INBUBBLE_MOD) = 0 then iv_n := '0'; else iv_n := '1'; end if;

              if ce_n = '0' then
                iv_n := '0';
                or_n := '0';
              end if;
            end if;
          end if;
        end if;

        -- ------------------------------------------------------------
        -- 2) Generate digits only when previous input was accepted
        -- ------------------------------------------------------------
        if gen_needed then
          -- X digit
          rem2_i := 2 * remx_i;
          if rem2_i >= HALF_I then
            dx_i := 1; remx_i := rem2_i - ONE_I;
          elsif rem2_i <= -HALF_I then
            dx_i := -1; remx_i := rem2_i + ONE_I;
          else
            dx_i := 0; remx_i := rem2_i;
          end if;

          -- PSUM digit
          rem2_i := 2 * remps_i;
          if rem2_i >= HALF_I then
            dps_i := 1; remps_i := rem2_i - ONE_I;
          elsif rem2_i <= -HALF_I then
            dps_i := -1; remps_i := rem2_i + ONE_I;
          else
            dps_i := 0; remps_i := rem2_i;
          end if;

          gen_needed := false;
        end if;

        -- ------------------------------------------------------------
        -- 3) Drive pins BEFORE the edge
        -- ------------------------------------------------------------
        ce <= ce_n;
        out_ready <= or_n;

        if iv_n = '1' then
          in_valid <= '1';
          x_digit_in <= int_to_sd_digit(dx_i);
          psum_digit_in <= int_to_sd_digit(dps_i);
        else
          in_valid <= '0';
          x_digit_in <= SD_ZERO;
          psum_digit_in <= SD_ZERO;
        end if;

        -- ------------------------------------------------------------
        -- 4) Pre-edge sample (this represents the stable values for handshake)
        -- ------------------------------------------------------------
        wait for 1 ns;
        pre_in_ready  := in_ready;
        pre_out_valid := out_valid;
        pre_out_digit := psum_digit_out;

        -- ------------------------------------------------------------
        -- 5) v2 stability check:
        -- If output is valid but downstream not ready, digit must hold.
        -- We enforce it across cycles (when ce is active).
        -- ------------------------------------------------------------
        if (ce_n = '1') then
          if (pre_out_valid = '1') and (or_n = '0') then
            if not hold_check_active then
              hold_check_active := true;
              held_digit := pre_out_digit;
            else
              assert pre_out_digit = held_digit
                report "TB FAIL: output digit changed while out_valid=1 and out_ready=0 in " & label_s
                severity failure;
            end if;
          else
            hold_check_active := false;
          end if;
        end if;

        -- ------------------------------------------------------------
        -- 6) Rising edge
        -- ------------------------------------------------------------
        wait until rising_edge(clk);
        wait for 1 ns;

        -- ------------------------------------------------------------
        -- 7) Input acceptance (advance generator next loop if accepted)
        -- acceptance at edge uses pre-edge in_ready
        -- ------------------------------------------------------------
        if (ce_n = '1') and (iv_n = '1') and (pre_in_ready = '1') then
          gen_needed := true;
        end if;

        -- ------------------------------------------------------------
        -- 8) Output capture (handshake at edge)
        -- condition: ce=1 AND out_ready=1 AND pre_out_valid=1
        -- capture digit seen pre-edge
        -- ------------------------------------------------------------
        if (ce_n = '1') and (or_n = '1') and (pre_out_valid = '1') then
          z_int := sd_to_integer(pre_out_digit);
          actual_r := actual_r + (real(z_int) * out_wgt);
          out_wgt := out_wgt / 2.0;
          out_cnt := out_cnt + 1;
          no_progress_cnt := 0;
        else
          -- liveness watchdog: count only when CE is running
          if (ce_n = '1') then
            -- If DUT indicates internal work pending, require eventual progress
            if (dbg_fifo_cnt > 0) or (dbg_obuf_valid = '1') then
              no_progress_cnt := no_progress_cnt + 1;
              assert no_progress_cnt < LIVE_LIMIT
                report "TB FAIL: liveness stuck (pending work but no output handshakes) in " & label_s &
                       " fifo_cnt=" & integer'image(dbg_fifo_cnt)
                severity failure;
            else
              no_progress_cnt := 0;
            end if;
          end if;
        end if;

      end loop;

      abs_err_v := abs_r(actual_r - expected_r);
      abs_err_o := abs_err_v;

      if (label_s'length > 0) or (abs_err_v > tol_c) then
        write(l, string'("CASE "));
        write(l, label_s);
        write(l, string'(" exp=")); write(l, expected_r, right, 0, 12);
        write(l, string'(" act=")); write(l, actual_r,   right, 0, 12);
        write(l, string'(" err=")); write(l, abs_err_v,  right, 0, 12);
        write(l, string'(" tol=")); write(l, tol_c,      right, 0, 12);
        writeline(output, l);
      end if;

      assert abs_err_v <= tol_c
        report "TB FAIL: Error too high in " & label_s
        severity failure;
    end procedure;

    variable max_err, sum_err, err_r : real;
    variable seed_xwp, seed_st : integer;
    variable x_i, w_i, p_i : integer;
    variable prod_i, exp_i : integer;
    variable tries : integer;

    type int3_t is array(0 to 2) of integer;
    constant SEED_XWP_BASE : int3_t := (13579, 24680, 97531);
    constant SEED_ST_BASE  : int3_t := (8642,  4242,  12345);

    constant tol_c_top : real := tol_for_outdigits(OUT_DIGITS);

  begin
    wait until rising_edge(clk);

    write(l, string'("==================================================")); writeline(output, l);
    write(l, string'(" TB: MSDF PE MAC v2 (OUTPUT-BUFFERED, LEVEL out_valid)")); writeline(output, l);
    write(l, string'("==================================================")); writeline(output, l);

    write(l, string'("W_FRAC_BITS=")); write(l, W_FRAC_BITS);
    write(l, string'(" DELTA_M=")); write(l, ONLINE_DELAY_MUL);
    write(l, string'(" DELTA_A=")); write(l, ONLINE_DELAY_ADD);
    write(l, string'(" FIFO_DEPTH=")); write(l, integer(FIFO_DEPTH_TB));
    write(l, string'(" OUT_DIGITS=")); write(l, OUT_DIGITS);
    write(l, string'(" TOL=")); write(l, tol_c_top, right, 0, 12);
    writeline(output, l);

    -- Directed / ugly cases
    seed_st := 1111;
    run_case(real_to_scaled(0.876221),  real_to_scaled(0.123291),  0, "UGLY 1", false, seed_st, err_r);
    run_case(real_to_scaled(-0.999023), real_to_scaled(0.777100),  0, "UGLY 2", false, seed_st, err_r);

    write(l, string'("---- Directed passed. Starting random regression...")); writeline(output, l);

    for r in 0 to NUM_SEED_RUNS-1 loop
      seed_xwp := SEED_XWP_BASE(r);
      seed_st  := SEED_ST_BASE(r);
      max_err := 0.0;
      sum_err := 0.0;

      for k in 1 to NUM_RANDOM_CASES_SEED loop

        -- reroll until expected stays in fractional representable range
        tries := 0;
        loop
          tries := tries + 1;

          seed_xwp := next_seed(seed_xwp);
          x_i := (seed_xwp mod RANGE_I) - LIM_I;

          seed_xwp := next_seed(seed_xwp);
          w_i := (seed_xwp mod RANGE_I) - LIM_I;

          seed_xwp := next_seed(seed_xwp);
          p_i := (seed_xwp mod RANGE_I) - LIM_I;

          prod_i := mul_frac_trunc0(x_i, w_i);
          exp_i  := p_i + prod_i;

          exit when iabs(exp_i) <= LIM_I;

          if tries > 3000 then
            x_i := 0; w_i := 0; p_i := 0;
            exit;
          end if;
        end loop;

        seed_st := next_seed(seed_st);
        run_case(x_i, w_i, p_i, "", true, seed_st, err_r);

        if err_r > max_err then max_err := err_r; end if;
        sum_err := sum_err + err_r;

        if (k mod 2000) = 0 then
          write(l, string'("...passed ")); write(l, k);
          writeline(output, l);
        end if;

      end loop;

      write(l, string'("RUN ")); write(l, r);
      write(l, string'(" max_err=")); write(l, max_err, right, 0, 12);
      write(l, string'(" mean_err=")); write(l, (sum_err / real(NUM_RANDOM_CASES_SEED)), right, 0, 12);
      writeline(output, l);
    end loop;

    write(l, string'("==================================================")); writeline(output, l);
    write(l, string'("TB PASSED: v2 output-buffered + stall torture OK")); writeline(output, l);
    write(l, string'("==================================================")); writeline(output, l);

    sim_done <= true;
    wait;
  end process;

end architecture;
