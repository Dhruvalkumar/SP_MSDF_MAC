-- ============================================================================
-- tb_msdf_pe_mac_r2_v3_out16_20k_stall200_waitvalid_stats.vhd
--
-- Same torture TB as your wait-for-valid file, plus performance stats:
--   • total cycles across all cases in a RUN
--   • CE-active cycles across all cases in a RUN
--   • total accepted inputs (in_fire equivalent)
--   • total output handshakes (out_fire equivalent at TB boundary)
--
-- Prints per RUN:
--   • avg_cycles/case
--   • in_accept per CE-cycle (how busy we keep the multiplier input)
--   • out_digits per CE-cycle (effective output bandwidth)
--   • ce_utilization (CE cycles / total cycles)
--
-- Use this to compare:
--   baseline v3 (reserve margin) vs v3 (mul_inflight in_ready)
-- ============================================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;
use ieee.std_logic_textio.all;

use work.msdf_mul_pkg_r2_core.all;

entity tb_msdf_pe_mac_r2_v3_out16_20k_stall200_waitvalid_stats is
end entity;

architecture sim of tb_msdf_pe_mac_r2_v3_out16_20k_stall200_waitvalid_stats is

  constant CLK_PERIOD : time := 10 ns;

  constant OUT_DIGITS : integer := 16;

  constant NUM_SEED_RUNS         : integer := 3;
  constant NUM_RANDOM_CASES_SEED : integer := 20000;

  -- Stall knobs
  constant CE_STALL_MOD      : integer := 7;
  constant INBUBBLE_MOD      : integer := 6;
  constant LONG_STALL_MOD    : integer := 233;
  constant LONG_STALL_LEN    : integer := 200;

  constant CASE_CYCLE_TIMEOUT : integer := 400000;

  -- FIFO depth sweep (run separate sims with 4 / 8)
  constant FIFO_DEPTH_TB : natural := 8;

  -- AXI-stream sink mode
  constant CONSUMER_WAITS_FOR_VALID_TB : boolean := true;

  -- Optional post-take bubbles even in wait-for-valid mode
  constant POST_TAKE_BUBBLE_MOD : integer := 9;  -- 1/9 chance
  constant POST_TAKE_BUBBLE_LEN : integer := 3;  -- hold ready low for 3 cycles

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

  -- debug from DUT (v3 exact list)
  signal dbg_fifo_cnt    : integer;
  signal dbg_mul_out_vld : std_logic;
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
      psum_digit_out => psum_digit_out,

      dbg_fifo_cnt    => dbg_fifo_cnt,
      dbg_mul_out_vld => dbg_mul_out_vld,
      dbg_adder_fire  => dbg_adder_fire,
      dbg_obuf_valid  => dbg_obuf_valid,
      dbg_out_fire    => dbg_out_fire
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
    variable l  : line;
    variable ll : line;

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

    procedure dump_debug(constant tag : in string) is
    begin
      write(ll, string'("DBG ")); write(ll, tag); writeline(output, ll);

      write(ll, string'("  fifo_cnt=")); write(ll, dbg_fifo_cnt);
      writeline(output, ll);

      write(ll, string'("  mul_out_vld=")); write(ll, std_logic'image(dbg_mul_out_vld));
      write(ll, string'(" adder_fire="));  write(ll, std_logic'image(dbg_adder_fire));
      write(ll, string'(" obuf_valid="));  write(ll, std_logic'image(dbg_obuf_valid));
      write(ll, string'(" out_fire="));    write(ll, std_logic'image(dbg_out_fire));
      writeline(output, ll);
    end procedure;

    -- One case + stats
    procedure run_case(
      constant x_i_in, w_i_in, ps_i_in : integer;
      constant label_s : in string;
      constant torture_en : in boolean;
      variable seed_stall : inout integer;
      variable abs_err_o  : out real;
      variable cycles_o   : out integer;
      variable ce_cycles_o: out integer;
      variable inacc_o    : out integer;
      variable ouths_o    : out integer
    ) is
      constant tol_c : real := tol_for_outdigits(OUT_DIGITS);

      variable x_i, w_i, ps_i : integer;
      variable prod_i, exp_i  : integer;
      variable expected_r     : real;

      variable remx_i, remps_i, rem2_i : integer;
      variable dx_i, dps_i : integer := 0;
      variable gen_needed : boolean := true;

      variable out_cnt : integer := 0;
      variable cycles  : integer := 0;

      variable ce_cycles : integer := 0;
      variable in_acc    : integer := 0;
      variable out_hs    : integer := 0;

      variable long_stall_left : integer := 0;
      variable post_take_bubble_left : integer := 0;

      variable ce_n, iv_n : std_logic;
      variable or_eff : std_logic := '1';

      variable pre_in_ready  : std_logic;
      variable pre_out_valid : std_logic;
      variable pre_out_digit : sd_digit_t;

      variable hold_check_active : boolean := false;
      variable held_digit : sd_digit_t := SD_ZERO;

      variable actual_r : real := 0.0;
      variable out_wgt  : real := 0.5;
      variable z_int    : integer;

      variable abs_err_v : real;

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
      ce_cycles := 0;
      in_acc := 0;
      out_hs := 0;

      long_stall_left := 0;
      post_take_bubble_left := 0;

      gen_needed := true;
      actual_r := 0.0;
      out_wgt := 0.5;

      hold_check_active := false;
      held_digit := SD_ZERO;
      no_progress_cnt := 0;

      while out_cnt < OUT_DIGITS loop
        cycles := cycles + 1;
        if cycles >= CASE_CYCLE_TIMEOUT then
          dump_debug("TIMEOUT " & label_s);
          assert false report "TB TIMEOUT in " & label_s severity failure;
        end if;

        -- 1) Decide CE + input valid
        if not torture_en then
          ce_n := '1';
          iv_n := '1';
        else
          if long_stall_left > 0 then
            ce_n := '0';
            iv_n := '0';
            long_stall_left := long_stall_left - 1;
          else
            seed_stall := next_seed(seed_stall);
            if (seed_stall mod LONG_STALL_MOD) = 0 then
              long_stall_left := LONG_STALL_LEN;
              ce_n := '0'; iv_n := '0';
            else
              if (seed_stall mod CE_STALL_MOD) = 0 then ce_n := '0'; else ce_n := '1'; end if;

              seed_stall := next_seed(seed_stall);
              if (seed_stall mod INBUBBLE_MOD) = 0 then iv_n := '0'; else iv_n := '1'; end if;

              if ce_n = '0' then
                iv_n := '0';
              end if;
            end if;
          end if;
        end if;

        if ce_n = '1' then
          ce_cycles := ce_cycles + 1;
        end if;

        -- 2) Generate digits only when previous input accepted
        if gen_needed then
          rem2_i := 2 * remx_i;
          if rem2_i >= HALF_I then
            dx_i := 1; remx_i := rem2_i - ONE_I;
          elsif rem2_i <= -HALF_I then
            dx_i := -1; remx_i := rem2_i + ONE_I;
          else
            dx_i := 0; remx_i := rem2_i;
          end if;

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

        -- 3) Drive pins before edge
        ce <= ce_n;

        if iv_n = '1' then
          in_valid <= '1';
          x_digit_in <= int_to_sd_digit(dx_i);
          psum_digit_in <= int_to_sd_digit(dps_i);
        else
          in_valid <= '0';
          x_digit_in <= SD_ZERO;
          psum_digit_in <= SD_ZERO;
        end if;

        -- 4) Provisional out_ready
        if CONSUMER_WAITS_FOR_VALID_TB then
          out_ready <= '0';
        else
          out_ready <= '1';
        end if;

        -- 5) Pre-edge sample
        wait for 1 ns;
        pre_in_ready  := in_ready;
        pre_out_valid := out_valid;
        pre_out_digit := psum_digit_out;

        -- Finalize out_ready for wait-for-valid mode
        if CONSUMER_WAITS_FOR_VALID_TB then
          if post_take_bubble_left > 0 then
            or_eff := '0';
          else
            if pre_out_valid = '1' then or_eff := '1'; else or_eff := '0'; end if;
          end if;
          out_ready <= or_eff;
        else
          or_eff := out_ready;
        end if;

        -- 6) Hold check when blocked
        if (ce_n = '1') then
          if (pre_out_valid = '1') and (or_eff = '0') then
            if not hold_check_active then
              hold_check_active := true;
              held_digit := pre_out_digit;
            else
              if pre_out_digit /= held_digit then
                dump_debug("HOLD_VIOLATION " & label_s);
                assert false
                  report "TB FAIL: output digit changed while out_valid=1 and out_ready=0 in " & label_s
                  severity failure;
              end if;
            end if;
          else
            hold_check_active := false;
          end if;
        end if;

        -- 7) Rising edge
        wait until rising_edge(clk);
        wait for 1 ns;

        -- 8) Input acceptance (TB-side in_fire equivalent)
        if (ce_n = '1') and (iv_n = '1') and (pre_in_ready = '1') then
          gen_needed := true;
          in_acc := in_acc + 1;
        end if;

        -- 9) Output capture (TB-side out_fire equivalent)
        if (ce_n = '1') and (or_eff = '1') and (pre_out_valid = '1') then
          z_int := sd_to_integer(pre_out_digit);
          actual_r := actual_r + (real(z_int) * out_wgt);
          out_wgt := out_wgt / 2.0;
          out_cnt := out_cnt + 1;
          out_hs := out_hs + 1;
          no_progress_cnt := 0;

          if CONSUMER_WAITS_FOR_VALID_TB and torture_en then
            seed_stall := next_seed(seed_stall);
            if (seed_stall mod POST_TAKE_BUBBLE_MOD) = 0 then
              post_take_bubble_left := POST_TAKE_BUBBLE_LEN;
            end if;
          end if;

        else
          if (ce_n = '1') then
            if (dbg_fifo_cnt > 0) or (dbg_obuf_valid = '1') then
              no_progress_cnt := no_progress_cnt + 1;
              if no_progress_cnt >= LIVE_LIMIT then
                dump_debug("LIVENESS_STUCK " & label_s);
                assert false
                  report "TB FAIL: liveness stuck (pending work but no output handshakes) in " & label_s
                  severity failure;
              end if;
            else
              no_progress_cnt := 0;
            end if;
          end if;
        end if;

        if post_take_bubble_left > 0 then
          post_take_bubble_left := post_take_bubble_left - 1;
        end if;

      end loop;

      abs_err_v := abs_r(actual_r - expected_r);
      abs_err_o := abs_err_v;

      cycles_o    := cycles;
      ce_cycles_o := ce_cycles;
      inacc_o     := in_acc;
      ouths_o     := out_hs;

      if abs_err_v > tol_c then
        dump_debug("NUM_FAIL " & label_s);

        write(ll, string'("CASE "));
        write(ll, label_s);
        write(ll, string'(" exp=")); write(ll, expected_r, right, 0, 12);
        write(ll, string'(" act=")); write(ll, actual_r,   right, 0, 12);
        write(ll, string'(" err=")); write(ll, abs_err_v,  right, 0, 12);
        write(ll, string'(" tol=")); write(ll, tol_c,      right, 0, 12);
        writeline(output, ll);

        assert false report "TB FAIL: Error too high in " & label_s severity failure;
      end if;

    end procedure;

    variable max_err, sum_err, err_r : real;
    variable seed_xwp, seed_st : integer;
    variable x_i, w_i, p_i : integer;
    variable prod_i, exp_i : integer;
    variable tries : integer;

    type int3_t is array(0 to 2) of integer;
    constant SEED_XWP_BASE : int3_t := (13579, 24680, 97531);
    constant SEED_ST_BASE  : int3_t := (8642,  4242,  12345);

    constant tol_top : real := tol_for_outdigits(OUT_DIGITS);

    -- RUN totals
    variable tot_cycles    : integer;
    variable tot_ce_cycles : integer;
    variable tot_inacc     : integer;
    variable tot_ouths     : integer;

    -- per-case stats
    variable c_cycles    : integer;
    variable c_ce_cycles : integer;
    variable c_inacc     : integer;
    variable c_ouths     : integer;

    function safe_div(a, b : integer) return real is
    begin
      if b = 0 then
        return 0.0;
      else
        return real(a) / real(b);
      end if;
    end function;

  begin
    wait until rising_edge(clk);

    write(l, string'("==================================================")); writeline(output, l);
    write(l, string'(" TB: MSDF PE MAC v3 (STALL TORTURE + WAIT-FOR-VALID + STATS)")); writeline(output, l);
    write(l, string'("==================================================")); writeline(output, l);

    write(l, string'("W_FRAC_BITS=")); write(l, W_FRAC_BITS);
    write(l, string'(" DELTA_M=")); write(l, ONLINE_DELAY_MUL);
    write(l, string'(" DELTA_A=")); write(l, ONLINE_DELAY_ADD);
    write(l, string'(" FIFO_DEPTH=")); write(l, integer(FIFO_DEPTH_TB));
    write(l, string'(" OUT_DIGITS=")); write(l, OUT_DIGITS);
    write(l, string'(" TOL=")); write(l, tol_top, right, 0, 12);
    write(l, string'(" WAIT_FOR_VALID=")); write(l, boolean'image(CONSUMER_WAITS_FOR_VALID_TB));
    writeline(output, l);

    -- Directed cases (not included in stats)
    seed_st := 1111;
    run_case(real_to_scaled(0.876221),  real_to_scaled(0.123291),  0, "UGLY 1", false, seed_st, err_r,
             c_cycles, c_ce_cycles, c_inacc, c_ouths);
    run_case(real_to_scaled(-0.999023), real_to_scaled(0.777100),  0, "UGLY 2", false, seed_st, err_r,
             c_cycles, c_ce_cycles, c_inacc, c_ouths);

    write(l, string'("---- Directed passed. Starting random regression...")); writeline(output, l);

    for r in 0 to NUM_SEED_RUNS-1 loop
      seed_xwp := SEED_XWP_BASE(r);
      seed_st  := SEED_ST_BASE(r);

      max_err := 0.0;
      sum_err := 0.0;

      tot_cycles    := 0;
      tot_ce_cycles := 0;
      tot_inacc     := 0;
      tot_ouths     := 0;

      for k in 1 to NUM_RANDOM_CASES_SEED loop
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
        run_case(x_i, w_i, p_i, "", true, seed_st, err_r,
                 c_cycles, c_ce_cycles, c_inacc, c_ouths);

        tot_cycles    := tot_cycles    + c_cycles;
        tot_ce_cycles := tot_ce_cycles + c_ce_cycles;
        tot_inacc     := tot_inacc     + c_inacc;
        tot_ouths     := tot_ouths     + c_ouths;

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

      -- Stats print
      write(l, string'("  stats: avg_cycles/case="));
      write(l, safe_div(tot_cycles, NUM_RANDOM_CASES_SEED), right, 0, 2);
      write(l, string'(" ce_util="));
      write(l, safe_div(tot_ce_cycles, tot_cycles), right, 0, 4);
      writeline(output, l);

      write(l, string'("         in_accept/ce="));
      write(l, safe_div(tot_inacc, tot_ce_cycles), right, 0, 4);
      write(l, string'(" out_digits/ce="));
      write(l, safe_div(tot_ouths, tot_ce_cycles), right, 0, 4);
      write(l, string'(" out_digits/cycle="));
      write(l, safe_div(tot_ouths, tot_cycles), right, 0, 4);
      writeline(output, l);

    end loop;

    write(l, string'("==================================================")); writeline(output, l);
    write(l, string'("TB PASSED: v3 torture + wait-for-valid + stats OK")); writeline(output, l);
    write(l, string'("==================================================")); writeline(output, l);

    sim_done <= true;
    wait;
  end process;

end architecture;
