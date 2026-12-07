--------------------------------------------------------------------------------
-- File:    vcu_top.vhd
-- Project: Vehicle Control Unit (VCU)
-- Brief:   Top-level vehicle control FSM

-- Date: 2026-12-07
-- Version: 0.1
-- Author: Planeson (carson.cpk@proton.me)
-- Copyright (c) 2026 Red Bird Racing
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.vcu_pkg.all;

entity vcu_top is
    generic (
        CLK_FREQ_HZ : positive := 50_000_000
    );
    port (
        clk           : in  std_logic;
        rst_n         : in  std_logic; -- active-low reset

        -- Inputs / conditioned signals
        drive_btn_act : in  std_logic;
        brake_pressed : in  std_logic;
        pedal_pressed : in  std_logic;
        hv_ready      : in  std_logic;
        force_stop    : in  std_logic;

        -- Outputs
        brake_light   : out std_logic;
        buzzer        : out std_logic;
        frg_led       : out std_logic;
        current_state : out car_status_t
    );
end entity vcu_top;

architecture rtl of vcu_top is
    constant CYCLES_PER_MS : positive := CLK_FREQ_HZ / 1000;

    signal clk_div_cnt   : integer range 0 to CYCLES_PER_MS - 1 := 0;
    signal tick_1ms      : std_logic := '0';

    signal state         : car_status_t := ST_INIT;
    signal next_state    : car_status_t;
    signal status_ms_cnt : unsigned(15 downto 0) := (others => '0');
    signal timer_clr     : std_logic;

    signal buzzer_reg    : std_logic := '0';
    signal frg_reg       : std_logic := '0';
    signal ams_en_reg    : std_logic := '0';
begin
    brake_light   <= brake_pressed;
    buzzer        <= buzzer_reg;
    frg_led       <= frg_reg;
    ams_start_en  <= ams_en_reg;
    current_state <= state;

	-- 1ms strobe
    p_ms_tick : process(clk)
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                clk_div_cnt <= 0;
                tick_1ms    <= '0';
            else
                if clk_div_cnt = CYCLES_PER_MS - 1 then
                    clk_div_cnt <= 0;
                    tick_1ms    <= '1';
                else
                    clk_div_cnt <= clk_div_cnt + 1;
                    tick_1ms    <= '0';
                end if;
            end if;
        end if;
    end process p_ms_tick;

    -- ms counter (for state transitions/timeouts)
    p_status_timer : process(clk)
    begin
        if rising_edge(clk) then
            if rst_n = '0' or timer_clr = '1' then
                status_ms_cnt <= (others => '0'); -- reset timers
            elsif tick_1ms = '1' then
                if status_ms_cnt < to_unsigned(65535, 16) then
                    status_ms_cnt <= status_ms_cnt + 1;	-- increment ms counter, max 65535ms (can rollover, as long as tracked time period < 65s then is fine)
                end if;
            end if;
        end if;
    end process p_status_timer;

    -- main fsm
    p_next_state : process(
        state,
        drive_btn_act,
        brake_pressed,
        pedal_pressed,
        hv_ready,
        force_stop,
        status_ms_cnt
    )
    begin
        next_state <= state;
        timer_clr  <= '0';

        if force_stop = '1' then
            -- Force stop returns car state to Init; clear timer if leaving another state
            next_state <= ST_INIT;
            if state /= ST_INIT then
                timer_clr <= '1';
            end if;
        else
            case state is
                when ST_DRIVE =>
                    -- Stay in ST_DRIVE once entered (no pedal-pressed reset in Drive)
                    next_state <= ST_DRIVE;

                when ST_INIT =>
                    if drive_btn_act = '1' and brake_pressed = '1' then
                        next_state <= ST_STARTIN;
                        timer_clr  <= '1';
                    end if;

                when ST_STARTIN =>
                    if drive_btn_act = '0' or brake_pressed = '0' then
                        next_state <= ST_INIT;
                        timer_clr  <= '1';
                    elsif hv_ready = '1' then
                        next_state <= ST_BUSSIN;
                        timer_clr  <= '1';
                    end if;

                when ST_BUSSIN =>
                    if status_ms_cnt >= BUSSIN_MS then
                        next_state <= ST_DRIVE;
                        timer_clr  <= '1';
                    end if;
            end case;

            -- Outside ST_DRIVE, pressing the pedal resets back to ST_INIT
            if next_state /= ST_DRIVE and pedal_pressed = '1' then
                next_state <= ST_INIT;
                timer_clr  <= '1';
            end if;
        end if;
    end process p_next_state;

    -- fsm outputs
    p_state_and_outputs : process(clk)
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                state      <= ST_INIT;
                buzzer_reg <= '0';
                frg_reg    <= '0';
            else
                state <= next_state;

                if force_stop = '1' then
                    buzzer_reg <= '0';
                    frg_reg    <= '0';
                else
                    case next_state is
                        when ST_INIT =>
                            buzzer_reg <= '0';
                            frg_reg    <= '0';

                        when ST_STARTIN =>
                            buzzer_reg <= '0';
                            frg_reg    <= '0';

                        when ST_BUSSIN =>
                            buzzer_reg <= '1';
                            frg_reg    <= '0';

                        when ST_DRIVE =>
                            buzzer_reg <= '0';
                            frg_reg    <= '1';
                    end case;
                end if;
            end if;
        end if;
    end process p_state_and_outputs;
end architecture rtl;