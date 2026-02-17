-- ============================================================================
-- msdf_pe_mac_r2_v3.vhd  (PERF: mul_inflight for in_ready + optional counters)
--
-- What changed vs your current v3:
--   • Add mul_inflight_q = (# in_fire) - (# mul_out_vld)
--     - increments on accepted multiplier input step (in_fire)
--     - decrements on multiplier output pulse (mul_out_vld), NOT ce-gated
--
--   • Use true reserved occupancy for in_ready:
--       reserved = fifo_cnt + mul_inflight_q
--     Because every accepted input step creates one future FIFO push.
--
--     Pop (adder_fire) frees one slot immediately at this edge, so:
--       in_ready = 1  iff  (fifo_cnt - pop_now + mul_inflight_q) < DEPTH_C
--     This guarantees that if an input is accepted, the future push cannot
--     overflow the FIFO, without pessimistic "1-slot margin" heuristics.
--
--   • Optional internal counters for throughput reporting (no port changes):
--       cnt_in_fire_q, cnt_mul_pulse_q, cnt_out_fire_q, fifo_max_q, outq_max_q
--
-- Notes:
--   • Multiplier out_valid pulse is NOT ce-gated -> FIFO push not ce-gated.
--   • Output is level-valid via output queue outq.
--   • Adder already protected by add_inflight + outq gating (kept).
-- ============================================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

entity msdf_pe_mac_r2_v4 is
  generic (
    DELTA_M_G    : natural := ONLINE_DELAY_MUL;
    DELTA_A_G    : natural := ONLINE_DELAY_ADD;
    FIFO_DEPTH_G : natural := 4
  );
  port (
    clk   : in  std_logic;
    rst_n : in  std_logic;
    ce    : in  std_logic;

    clear : in std_logic := '0';

    -- Input stream (backpressure)
    in_valid      : in  std_logic;
    in_ready      : out std_logic;
    x_digit_in    : in  sd_digit_t;
    psum_digit_in : in  sd_digit_t;

    -- Weight constant
    w_weight_in   : in  w_fixed_t;

    -- Output stream (backpressure)
    out_valid      : out std_logic;
    out_ready      : in  std_logic;
    psum_digit_out : out sd_digit_t;

    -- Debug taps (observation only)
    dbg_fifo_cnt    : out integer;
    dbg_mul_out_vld : out std_logic;
    dbg_adder_fire  : out std_logic;
    dbg_obuf_valid  : out std_logic;
    dbg_out_fire    : out std_logic
  );
end entity;

architecture rtl of msdf_pe_mac_r2_v4 is

  constant DEPTH_C : integer := integer(FIFO_DEPTH_G);

  -- Recommended minimum FIFO depth = DELTA_M + 1 (for DELTA_M=3 => 4)
  constant MIN_DEPTH_C : integer := integer(DELTA_M_G) + 1;

  signal rst_int_n : std_logic;

  -- ----------------------------
  -- Input handshake
  -- ----------------------------
  signal in_ready_s : std_logic := '0';
  signal in_valid_g : std_logic := '0';
  signal in_fire    : std_logic := '0';

  -- Multiplier warmup tracking (kept; may still be useful for reporting)
  signal mul_warm_cnt_q : natural range 0 to DELTA_M_G := 0;

  -- NEW: Multiplier in-flight outputs
  -- Counts accepted input steps whose mul_out_vld has NOT happened yet.
  -- Bounded by FIFO depth because we never reserve more than DEPTH_C slots.
  signal mul_inflight_q : integer range 0 to DEPTH_C := 0;

  -- ----------------------------
  -- Multiplier interface
  -- ----------------------------
  signal mul_p_digit : sd_digit_t := SD_ZERO;
  signal mul_out_vld : std_logic  := '0'; -- 1-cycle pulse (NOT ce-gated)

  -- psum aligned to multiplier output digit index
  signal psum_aligned : sd_digit_t := SD_ZERO;

  -- ----------------------------
  -- Pair FIFO (mul + aligned psum)
  -- ----------------------------
  type sd_mem_t is array (0 to DEPTH_C-1) of sd_digit_t;

  signal fifo_mul  : sd_mem_t := (others => SD_ZERO);
  signal fifo_psum : sd_mem_t := (others => SD_ZERO);

  signal wr_ptr   : integer range 0 to DEPTH_C-1 := 0;
  signal rd_ptr   : integer range 0 to DEPTH_C-1 := 0;
  signal fifo_cnt : integer range 0 to DEPTH_C   := 0;

  signal fifo_head_mul : sd_digit_t := SD_ZERO;
  signal fifo_head_ps  : sd_digit_t := SD_ZERO;

  signal push_fire : std_logic := '0';
  signal pop_fire  : std_logic := '0';

  -- ----------------------------
  -- Adder + output queue
  -- ----------------------------
  signal adder_fire  : std_logic := '0';
  signal add_z_digit : sd_digit_t := SD_ZERO;
  signal add_out_vld : std_logic  := '0'; -- 1-cycle pulse

  constant OUTQ_DEPTH_C : integer := integer(DELTA_A_G) + 2;

  type outq_mem_t is array (0 to OUTQ_DEPTH_C-1) of sd_digit_t;

  signal outq_mem  : outq_mem_t := (others => SD_ZERO);
  signal outq_wr   : integer range 0 to OUTQ_DEPTH_C-1 := 0;
  signal outq_rd   : integer range 0 to OUTQ_DEPTH_C-1 := 0;
  signal outq_cnt  : integer range 0 to OUTQ_DEPTH_C   := 0;

  signal add_inflight_q : integer range 0 to OUTQ_DEPTH_C := 0;

  signal out_fire : std_logic := '0';

  -- ----------------------------
  -- Optional performance counters (no port changes)
  -- Probe in sim/waveforms for Phase-1 throughput report.
  -- ----------------------------
  signal cnt_in_fire_q    : natural := 0;
  signal cnt_mul_pulse_q  : natural := 0;
  signal cnt_out_fire_q   : natural := 0;
  signal fifo_max_q       : natural := 0;
  signal outq_max_q       : natural := 0;

begin

  -- synthesis translate_off
  assert DEPTH_C >= 2
    report "msdf_pe_mac_r2_v3: FIFO_DEPTH_G must be >= 2"
    severity failure;

  assert DEPTH_C >= MIN_DEPTH_C
    report "msdf_pe_mac_r2_v3: FIFO_DEPTH_G too small. Recommended FIFO_DEPTH_G >= DELTA_M_G+1."
    severity failure;

  assert OUTQ_DEPTH_C >= 2
    report "msdf_pe_mac_r2_v3: OUTQ_DEPTH_C must be >= 2"
    severity failure;
  -- synthesis translate_on

  rst_int_n <= rst_n and (not clear);

  -- FIFO head (combinational)
  fifo_head_mul <= fifo_mul(rd_ptr)  when fifo_cnt > 0 else SD_ZERO;
  fifo_head_ps  <= fifo_psum(rd_ptr) when fifo_cnt > 0 else SD_ZERO;

  -- Output is LEVEL valid (queue nonempty)
  out_valid      <= '1' when outq_cnt > 0 else '0';
  psum_digit_out <= outq_mem(outq_rd) when outq_cnt > 0 else SD_ZERO;

  -- Output handshake (keeping your existing "ce participates" semantics)
  out_fire <= '1' when (ce = '1' and outq_cnt > 0 and out_ready = '1') else '0';

  -- --------------------------------------------------------------------------
  -- Adder fire decision (unchanged; protected by outq + add_inflight)
  -- --------------------------------------------------------------------------
  comb_adder_fire : process(rst_int_n, ce, fifo_cnt, outq_cnt, add_inflight_q, out_ready)
    variable pop_out_i  : integer;
    variable promised_i : integer;
  begin
    if rst_int_n = '0' then
      adder_fire <= '0';
    else
      if (ce = '1') and (outq_cnt > 0) and (out_ready = '1') then
        pop_out_i := 1;
      else
        pop_out_i := 0;
      end if;

      promised_i := outq_cnt + add_inflight_q + 1 - pop_out_i;

      if (ce = '1') and (fifo_cnt > 0) and (promised_i <= OUTQ_DEPTH_C) then
        adder_fire <= '1';
      else
        adder_fire <= '0';
      end if;
    end if;
  end process;

  -- FIFO push/pop intents
  push_fire <= mul_out_vld;   -- NOT ce-gated
  pop_fire  <= adder_fire;    -- pop FIFO when adder consumes head

  -- --------------------------------------------------------------------------
  -- NEW in_ready using true multiplier in-flight reservation
  --
  -- reserved slots = fifo_cnt + mul_inflight_q
  -- mul_out_vld does NOT change reserved slots (it moves 1 from inflight -> fifo)
  --
  -- adder_fire pops 1 from FIFO at this edge (if ce=1 and fifo_cnt>0 etc),
  -- which frees one reserved slot immediately.
  --
  -- To accept a new input step safely, we must be able to reserve +1 slot:
  --   (fifo_cnt - pop_now + mul_inflight_q) + 1 <= DEPTH_C
  -- <=> (fifo_cnt - pop_now + mul_inflight_q) < DEPTH_C
  -- --------------------------------------------------------------------------
  comb_ready : process(rst_int_n, fifo_cnt, adder_fire, mul_inflight_q)
    variable pop_now_i : integer;
    variable base_res  : integer;
  begin
    if rst_int_n = '0' then
      in_ready_s <= '0';
    else
      if adder_fire = '1' then pop_now_i := 1; else pop_now_i := 0; end if;

      base_res := fifo_cnt - pop_now_i + mul_inflight_q;

      if base_res < DEPTH_C then
        in_ready_s <= '1';
      else
        in_ready_s <= '0';
      end if;
    end if;
  end process;

  in_ready <= in_ready_s;

  -- Gate multiplier input with ready
  in_valid_g <= in_valid and in_ready_s;
  in_fire    <= '1' when (ce = '1' and in_valid_g = '1') else '0';

  -- --------------------------------------------------------------------------
  -- Track multiplier warmup accepted steps (kept)
  -- --------------------------------------------------------------------------
  process(clk)
  begin
    if rising_edge(clk) then
      if rst_int_n = '0' then
        mul_warm_cnt_q <= 0;
      else
        if in_fire = '1' then
          if mul_warm_cnt_q < DELTA_M_G then
            mul_warm_cnt_q <= mul_warm_cnt_q + 1;
          end if;
        end if;
      end if;
    end if;
  end process;

  -- --------------------------------------------------------------------------
  -- NEW: Track multiplier in-flight outputs:
  --   mul_inflight += in_fire - mul_out_vld
  -- Note: mul_out_vld must be counted even when ce=0 (pulse not ce-gated).
  -- --------------------------------------------------------------------------
  process(clk)
    variable nxt : integer;
    variable inc_i : integer;
    variable dec_i : integer;
  begin
    if rising_edge(clk) then
      if rst_int_n = '0' then
        mul_inflight_q <= 0;
      else
        if in_fire = '1' then inc_i := 1; else inc_i := 0; end if;
        if mul_out_vld = '1' then dec_i := 1; else dec_i := 0; end if;

        nxt := mul_inflight_q + inc_i - dec_i;

        -- synthesis translate_off
        assert nxt >= 0
          report "msdf_pe_mac_r2_v3: mul_inflight underflow (unexpected)"
          severity failure;
        assert nxt <= DEPTH_C
          report "msdf_pe_mac_r2_v3: mul_inflight overflow (in_ready gating bug)"
          severity failure;
        -- synthesis translate_on

        if nxt < 0 then
          mul_inflight_q <= 0;
        elsif nxt > DEPTH_C then
          mul_inflight_q <= DEPTH_C;
        else
          mul_inflight_q <= nxt;
        end if;
      end if;
    end if;
  end process;

  -- --------------------------------------------------------------------------
  -- Multiplier
  -- --------------------------------------------------------------------------
  u_mul : entity work.new_msdf_core_seq_r2_dbg_clean
    port map (
      clk         => clk,
      rst_n       => rst_int_n,
      ce          => ce,
      x_digit_in  => x_digit_in,
      y_vector_in => w_weight_in,
      in_valid    => in_valid_g,
      p_digit_out => mul_p_digit,
      out_valid   => mul_out_vld,
      dbg_w_reg     => open,
      dbg_w_next    => open,
      dbg_h1_term   => open,
      dbg_v_term    => open,
      dbg_v_hat     => open,
      dbg_p_raw     => open,
      dbg_init_mode => open
    );

  -- --------------------------------------------------------------------------
  -- Delay psum by DELTA_M_G accepted input steps (shift on in_fire)
  -- --------------------------------------------------------------------------
  gen_psum_delay0 : if DELTA_M_G = 0 generate
    psum_aligned <= psum_digit_in;
  end generate;

  gen_psum_delayN : if DELTA_M_G > 0 generate
    signal psum_pipe : sd_digit_array(0 to integer(DELTA_M_G));
  begin
    process(clk)
    begin
      if rising_edge(clk) then
        if rst_int_n = '0' then
          psum_pipe <= (others => SD_ZERO);
        else
          if in_fire = '1' then
            psum_pipe(0) <= psum_digit_in;
            for i in 1 to integer(DELTA_M_G) loop
              psum_pipe(i) <= psum_pipe(i-1);
            end loop;
          end if;
        end if;
      end if;
    end process;

    psum_aligned <= psum_pipe(integer(DELTA_M_G));
  end generate;

  -- --------------------------------------------------------------------------
  -- Pair FIFO update: pop first, then push
  -- --------------------------------------------------------------------------
  process(clk)
    variable push : boolean;
    variable pop  : boolean;
    variable wr_n  : integer;
    variable rd_n  : integer;
    variable cnt_n : integer;
  begin
    if rising_edge(clk) then
      if rst_int_n = '0' then
        fifo_mul  <= (others => SD_ZERO);
        fifo_psum <= (others => SD_ZERO);
        wr_ptr    <= 0;
        rd_ptr    <= 0;
        fifo_cnt  <= 0;
      else
        push := (push_fire = '1');
        pop  := (pop_fire  = '1');

        wr_n  := wr_ptr;
        rd_n  := rd_ptr;
        cnt_n := fifo_cnt;

        if pop then
          rd_n := rd_n + 1;
          if rd_n = DEPTH_C then rd_n := 0; end if;
          cnt_n := cnt_n - 1;
        end if;

        if push then
          -- synthesis translate_off
          assert cnt_n < DEPTH_C
            report "msdf_pe_mac_r2_v3: FIFO overflow"
            severity failure;
          -- synthesis translate_on

          fifo_mul(wr_n)  <= mul_p_digit;
          fifo_psum(wr_n) <= psum_aligned;

          wr_n := wr_n + 1;
          if wr_n = DEPTH_C then wr_n := 0; end if;
          cnt_n := cnt_n + 1;
        end if;

        wr_ptr   <= wr_n;
        rd_ptr   <= rd_n;
        fifo_cnt <= cnt_n;
      end if;
    end if;
  end process;

  -- --------------------------------------------------------------------------
  -- Adder: step only on adder_fire
  -- --------------------------------------------------------------------------
  u_add : entity work.new_msdf_add_core_seq_r2_dbg_clean
    generic map (
      DELTA_G => DELTA_A_G
    )
    port map (
      clk         => clk,
      rst_n       => rst_int_n,
      ce          => ce,
      x_digit_in  => fifo_head_ps,
      y_digit_in  => fifo_head_mul,
      in_valid    => adder_fire,
      z_digit_out => add_z_digit,
      out_valid   => add_out_vld,
      dbg_init_mode => open,
      dbg_sum_xy    => open,
      dbg_p_reg     => open
    );

  -- --------------------------------------------------------------------------
  -- Track adder inflight outputs: add_inflight += adder_fire - add_out_vld
  -- --------------------------------------------------------------------------
  process(clk)
    variable nxt : integer;
    variable inc_i : integer;
    variable dec_i : integer;
  begin
    if rising_edge(clk) then
      if rst_int_n = '0' then
        add_inflight_q <= 0;
      else
        if adder_fire = '1' then inc_i := 1; else inc_i := 0; end if;
        if add_out_vld = '1' then dec_i := 1; else dec_i := 0; end if;

        nxt := add_inflight_q + inc_i - dec_i;

        -- synthesis translate_off
        assert nxt >= 0
          report "msdf_pe_mac_r2_v3: add_inflight underflow (unexpected)"
          severity failure;
        assert nxt <= OUTQ_DEPTH_C
          report "msdf_pe_mac_r2_v3: add_inflight overflow (OUTQ_DEPTH too small)"
          severity failure;
        -- synthesis translate_on

        if nxt < 0 then
          add_inflight_q <= 0;
        elsif nxt > OUTQ_DEPTH_C then
          add_inflight_q <= OUTQ_DEPTH_C;
        else
          add_inflight_q <= nxt;
        end if;
      end if;
    end if;
  end process;

  -- --------------------------------------------------------------------------
  -- Output queue update: pop first, then push (push is NOT ce-gated)
  -- --------------------------------------------------------------------------
  process(clk)
    variable push : boolean;
    variable pop  : boolean;
    variable wr_n : integer;
    variable rd_n : integer;
    variable cnt_n: integer;
  begin
    if rising_edge(clk) then
      if rst_int_n = '0' then
        outq_mem <= (others => SD_ZERO);
        outq_wr  <= 0;
        outq_rd  <= 0;
        outq_cnt <= 0;
      else
        push := (add_out_vld = '1');
        pop  := (out_fire    = '1');

        wr_n  := outq_wr;
        rd_n  := outq_rd;
        cnt_n := outq_cnt;

        if pop then
          rd_n := rd_n + 1;
          if rd_n = OUTQ_DEPTH_C then rd_n := 0; end if;
          cnt_n := cnt_n - 1;
        end if;

        if push then
          -- synthesis translate_off
          assert cnt_n < OUTQ_DEPTH_C
            report "msdf_pe_mac_r2_v3: OUTQ overflow (should be prevented by adder_fire gating)"
            severity failure;
          -- synthesis translate_on

          outq_mem(wr_n) <= add_z_digit;

          wr_n := wr_n + 1;
          if wr_n = OUTQ_DEPTH_C then wr_n := 0; end if;
          cnt_n := cnt_n + 1;
        end if;

        outq_wr  <= wr_n;
        outq_rd  <= rd_n;
        outq_cnt <= cnt_n;
      end if;
    end if;
  end process;

  -- --------------------------------------------------------------------------
  -- Optional performance counters
  -- --------------------------------------------------------------------------
  process(clk)
  begin
    if rising_edge(clk) then
      if rst_int_n = '0' then
        cnt_in_fire_q   <= 0;
        cnt_mul_pulse_q <= 0;
        cnt_out_fire_q  <= 0;
        fifo_max_q      <= 0;
        outq_max_q      <= 0;
      else
        if in_fire = '1' then
          cnt_in_fire_q <= cnt_in_fire_q + 1;
        end if;

        if mul_out_vld = '1' then
          cnt_mul_pulse_q <= cnt_mul_pulse_q + 1;
        end if;

        if out_fire = '1' then
          cnt_out_fire_q <= cnt_out_fire_q + 1;
        end if;

        if natural(fifo_cnt) > fifo_max_q then
          fifo_max_q <= natural(fifo_cnt);
        end if;

        if natural(outq_cnt) > outq_max_q then
          outq_max_q <= natural(outq_cnt);
        end if;
      end if;
    end if;
  end process;

  -- --------------------------------------------------------------------------
  -- Debug (keep same names for TB)
  -- --------------------------------------------------------------------------
  dbg_fifo_cnt    <= fifo_cnt;
  dbg_mul_out_vld <= mul_out_vld;
  dbg_adder_fire  <= adder_fire;
  dbg_obuf_valid  <= '1' when outq_cnt > 0 else '0';
  dbg_out_fire    <= out_fire;

end architecture;
