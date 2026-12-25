// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for ShengDisplayStandby.h (C11 & C++17 ASan/UBSan).
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../ShengDisplayStandby.h"

static unsigned g_checks = 0;
#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "%s:%d: FAILED: %s\n", __FILE__, __LINE__, #expr); \
        exit(1); \
    } \
    __atomic_fetch_add(&g_checks, 1u, __ATOMIC_RELAXED); \
} while (0)

static void test_ktz8866_bl_en(void)
{
    // Typical bootloader BL_EN = 0x5f (bit 6 BL_EN + bits 4:0 = 5 LED sinks enabled).
    CHECK(sheng_ktz8866_bl_en_value(0x5fu, 0) == 0x1fu);
    CHECK(sheng_ktz8866_bl_en_value(0x5fu, 1) == 0x5fu);
    // Preserve reserved/high bits (bits 7, 5) and partial sink masks while toggling only bit 6.
    CHECK(sheng_ktz8866_bl_en_value(0xeau, 0) == 0xaau);
    CHECK(sheng_ktz8866_bl_en_value(0xaau, 1) == 0xeau);
    CHECK(sheng_ktz8866_bl_en_value(0x1fu, 0) == 0x1fu);
    CHECK(sheng_ktz8866_bl_en_value(0x1fu, 1) == 0x5fu);
    CHECK(SHENG_KTZ8866_REG_BL_EN == 0x08u);
    CHECK(SHENG_KTZ8866_BL_EN_BIT == 0x40u);
}

static void test_dsi_6g_offsets_and_dcs_packing(void)
{
    // Verify DSI 6G v2.7 +4 shift matches sm8550_dsi_cfg.io_offset = DSI_6G_REG_SHIFT.
    CHECK(SHENG_DSI_RAW_HW_VERSION == 0x000u);
    CHECK(sheng_dsi_reg_off(SHENG_DSI_XML_CTRL) == 0x004u);
    CHECK(sheng_dsi_reg_off(SHENG_DSI_XML_STATUS0) == 0x008u);
    CHECK(sheng_dsi_reg_off(SHENG_DSI_XML_VID_CFG0) == 0x010u);
    CHECK(sheng_dsi_reg_off(SHENG_DSI_XML_CMD_DMA_CTRL) == 0x03cu);
    CHECK(sheng_dsi_reg_off(SHENG_DSI_XML_DMA_BASE) == 0x048u);
    CHECK(sheng_dsi_reg_off(SHENG_DSI_XML_DMA_LEN) == 0x04cu);
    CHECK(sheng_dsi_reg_off(SHENG_DSI_XML_TRIG_DMA) == 0x090u);
    CHECK(sheng_dsi_reg_off(SHENG_DSI_XML_LANE_STATUS) == 0x0a8u);
    CHECK(sheng_dsi_reg_off(SHENG_DSI_XML_LANE_CTRL) == 0x0acu);
    CHECK(sheng_dsi_reg_off(SHENG_DSI_XML_INTR_CTRL) == 0x110u);
    CHECK(sheng_dsi_reg_off(SHENG_DSI_XML_RESET) == 0x118u);
    CHECK(sheng_dsi_reg_off(SHENG_DSI_XML_CLK_CTRL) == 0x11cu);
    CHECK(sheng_dsi_reg_off(SHENG_DSI_XML_CLK_STATUS) == 0x120u);

    // MSM DSI 6G DMA short-write packing (dsi_host.c:dsi_cmd_dma_add):
    // byte0=cmd, byte1=param, byte2=(vc<<6)|dt, byte3=LAST(0x80).
    uint8_t pkt[4] = {0, 0, 0, 0};
    sheng_dsi_pack_dcs_short(0u, SHENG_MIPI_DCS_SET_DISPLAY_OFF, 0, 0x99u, 1, pkt);
    CHECK(pkt[0] == 0x28u && pkt[1] == 0x00u && pkt[2] == 0x05u && pkt[3] == 0x80u);
    CHECK(sheng_dsi_pack_dcs_short_u32(0u, 0x28u, 0, 0u, 1) == 0x80050028u);

    CHECK(sheng_dsi_pack_dcs_short_u32(0u, SHENG_MIPI_DCS_ENTER_SLEEP_MODE, 0, 0u, 1) == 0x80050010u);
    CHECK(sheng_dsi_pack_dcs_short_u32(0u, SHENG_MIPI_DCS_EXIT_SLEEP_MODE, 0, 0u, 1) == 0x80050011u);
    CHECK(sheng_dsi_pack_dcs_short_u32(0u, SHENG_MIPI_DCS_SET_DISPLAY_ON, 0, 0u, 1) == 0x80050029u);

    // Parameterized short write (0x15), non-zero VC=2, batched (last_pkt=0).
    sheng_dsi_pack_dcs_short(2u, 0x51u, 1, 0x7fu, 0, pkt);
    CHECK(pkt[0] == 0x51u && pkt[1] == 0x7fu && pkt[2] == 0x95u && pkt[3] == 0x00u);
    CHECK(sheng_dsi_pack_dcs_short_u32(2u, 0x51u, 1, 0x7fu, 0) == 0x00957f51u);

    // DSI_CTRL LP CMD & paused masks (live bootloader ctrl = 0x1f7).
    CHECK(sheng_dsi_ctrl_for_lp_cmd(0x1f7u) == 0x1f5u);
    CHECK(sheng_dsi_ctrl_paused(0x1f7u) == 0x1f0u);
    // INTR_CTRL W1C helper preserves IRQ enable masks (odd bits) and sets only requested status bits.
    CHECK(sheng_dsi_intr_clear_word(0x10000u, SHENG_DSI_IRQ_CMD_DMA_DONE) == 0x1u);
    CHECK(sheng_dsi_intr_clear_word(0x02020001u, SHENG_DSI_IRQ_CMD_DMA_DONE | SHENG_DSI_IRQ_VIDEO_DONE) == 0x02030001u);
    // MDSS SMMU 32-bit identity DMA range validator [0x80000000, 0x100000000).
    CHECK(sheng_disp_dma_pa_valid(0x80000000ull, 4096u) == 1);
    CHECK(sheng_disp_dma_pa_valid(0xbab00000ull, 4096u) == 1);
    CHECK(sheng_disp_dma_pa_valid(0xfffff000ull, 4096u) == 1);
    CHECK(sheng_disp_dma_pa_valid(0x7ffff000ull, 4096u) == 0);
    CHECK(sheng_disp_dma_pa_valid(0x100000000ull, 4096u) == 0);
    CHECK(sheng_disp_dma_pa_valid(0xfffff800ull, 4096u) == 0);
    CHECK(sheng_disp_dma_pa_valid(0xbab00001ull, 4096u) == 0);
    CHECK(sheng_disp_dma_pa_valid(0xbab00000ull, 0u) == 0);
}

static void test_disp_cc_order_and_clock_guard(void)
{
    // Exact reverse symmetry between gate and ungate orders; leaf pclks gated first, mdp last.
    CHECK(sheng_disp_cc_gate_reg(0u) == SHENG_DISP_CC_PCLK0_CBCR);
    CHECK(sheng_disp_cc_gate_reg(SHENG_DISP_CC_GATE_COUNT - 1u) == SHENG_DISP_CC_MDP_CBCR);
    CHECK(sheng_disp_cc_ungate_reg(0u) == SHENG_DISP_CC_MDP_CBCR);
    CHECK(sheng_disp_cc_ungate_reg(SHENG_DISP_CC_GATE_COUNT - 1u) == SHENG_DISP_CC_PCLK0_CBCR);
    CHECK(sheng_disp_cc_gate_reg(SHENG_DISP_CC_GATE_COUNT) == 0u);
    CHECK(sheng_disp_cc_ungate_reg(SHENG_DISP_CC_GATE_COUNT) == 0u);

    for (unsigned i = 0; i < SHENG_DISP_CC_GATE_COUNT; ++i) {
        const uint32_t g = sheng_disp_cc_gate_reg(i);
        const uint32_t u = sheng_disp_cc_ungate_reg((SHENG_DISP_CC_GATE_COUNT - 1u) - i);
        CHECK(g != 0u && g == u);
        // Must NEVER gate AHB, RSCC AHB, or MDSS_GDSC.
        CHECK(g != SHENG_DISP_CC_AHB_CBCR);
        CHECK(g != SHENG_DISP_CC_RSCC_AHB_CBCR);
        CHECK(g != SHENG_DISP_CC_NON_GDSC_AHB_CBCR);
        CHECK(g != SHENG_DISP_CC_MDSS_GDSC);
        // Every entry unique.
        for (unsigned j = i + 1u; j < SHENG_DISP_CC_GATE_COUNT; ++j) {
            CHECK(g != sheng_disp_cc_gate_reg(j));
        }
    }

    // MMIO clock readiness guard: requires GDSC PWR_ON (bit 31 = 1) AND AHB CLK_OFF (bit 31 = 0).
    CHECK(sheng_disp_mmio_clocks_ready(SHENG_DISP_CC_GDSC_PWR_ON, SHENG_DISP_CC_CBCR_ENABLE) == 1);
    CHECK(sheng_disp_mmio_clocks_ready(0u, SHENG_DISP_CC_CBCR_ENABLE) == 0);
    CHECK(sheng_disp_mmio_clocks_ready(SHENG_DISP_CC_GDSC_PWR_ON, SHENG_DISP_CC_CBCR_CLK_OFF) == 0);
    CHECK(sheng_disp_mmio_clocks_ready(0u, SHENG_DISP_CC_CBCR_CLK_OFF) == 0);
    CHECK(sheng_disp_cbcr_is_running(0x1u) == 1);
    CHECK(sheng_disp_cbcr_is_running(0x0u) == 0);
    CHECK(sheng_disp_cbcr_is_running(0x80000000u) == 0);
    CHECK(sheng_disp_cbcr_is_running(0x80000001u) == 0);
}

static void test_standby_fsm_and_formatter(void)
{
    struct sheng_disp_standby_decision d;

    // OFF (0) and AUDIT (1) never emit active mutations.
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_OFF, SHENG_DISP_STATE_AWAKE, 1, 1, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_NONE && d.next_state == SHENG_DISP_STATE_AWAKE);
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_AUDIT, SHENG_DISP_STATE_AWAKE, 1, 1, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_NONE && d.next_state == SHENG_DISP_STATE_AWAKE);
    // Runtime downgrade from mode 2/3 -> 0/1 while ASLEEP forces a clean wake exit.
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_AUDIT, SHENG_DISP_STATE_ASLEEP, 1, 0, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_EXIT_CLKGATE && d.next_state == SHENG_DISP_STATE_WAKING);
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_OFF, SHENG_DISP_STATE_ASLEEP, 1, 0, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_EXIT_CLKGATE && d.next_state == SHENG_DISP_STATE_WAKING);

    // Stage 1C (SOFT = 2): enter on want_off or system sleep, exit on wake.
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_SOFT, SHENG_DISP_STATE_AWAKE, 1, 0, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_ENTER_SOFT && d.next_state == SHENG_DISP_STATE_SLEEPING);
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_SOFT, SHENG_DISP_STATE_ASLEEP, 1, 0, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_NONE && d.next_state == SHENG_DISP_STATE_ASLEEP);
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_SOFT, SHENG_DISP_STATE_ASLEEP, 0, 0, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_EXIT_SOFT && d.next_state == SHENG_DISP_STATE_WAKING);
    // System sleep alone triggers entry even if want_off == 0.
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_CLKGATE, SHENG_DISP_STATE_AWAKE, 0, 1, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_ENTER_CLKGATE && d.next_state == SHENG_DISP_STATE_SLEEPING);
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_CLKGATE, SHENG_DISP_STATE_ASLEEP, 0, 0, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_EXIT_CLKGATE && d.next_state == SHENG_DISP_STATE_WAKING);

    // Repeated timeouts disarm to FAULTED and force ABORT_TO_AWAKE if asleep/sleeping.
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_SOFT, SHENG_DISP_STATE_ASLEEP, 1, 0, SHENG_DISP_STANDBY_MAX_TIMEOUTS);
    CHECK(d.action == SHENG_DISP_ACTION_ABORT_TO_AWAKE && d.next_state == SHENG_DISP_STATE_FAULTED);
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_SOFT, SHENG_DISP_STATE_AWAKE, 1, 0, SHENG_DISP_STANDBY_MAX_TIMEOUTS);
    CHECK(d.action == SHENG_DISP_ACTION_NONE && d.next_state == SHENG_DISP_STATE_FAULTED);
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_CLKGATE, SHENG_DISP_STATE_FAULTED, 1, 1, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_NONE && d.next_state == SHENG_DISP_STATE_FAULTED);

    // Formatter checks (rows 0..3, out-of-range row, and tiny-buffer truncation safety).
    struct sheng_disp_standby_audit a;
    memset(&a, 0, sizeof a);
    a.requested_mode = 1u;
    a.active_mode = 1u;
    a.stage = 2;
    a.mmio_ready = 1u;
    a.samples = 7u;
    a.mdss_gdsc = 0x80000001u;
    a.ahb = 0x1u;
    a.mdp_version = 0x90020000u;
    a.intf_timing_en[0] = 1u;
    a.intf_status[0] = 1u;
    a.dsi[0].hw_version = 0x20070000u;
    a.dsi[0].ctrl = 0x1f3u;
    a.dsi[1].hw_version = 0x20070000u;
    a.dsi[1].ctrl = 0x1f3u;
    a.fsm_state = SHENG_DISP_STATE_ASLEEP;
    a.clocks_gated = 1u;
    a.sleeps = 3u;
    a.wakes = 2u;
    a.dcs_tx_ok = 10u;
    a.dma_pa = 0xbab01000u;
    a.saved_cbcr_mask = 0x5ffu;

    char buf[256];
    CHECK(sheng_disp_standby_format_row(&a, 0u, buf, sizeof buf) > 0u);
    CHECK(strstr(buf, "[disp standby] req=1 mode=1 st=2 rdy=1 n=7 gdsc=0x80000001") != NULL);
    CHECK(sheng_disp_standby_format_row(&a, 1u, buf, sizeof buf) > 0u);
    CHECK(strstr(buf, "[disp intf] mdp_ver=0x90020000 i1:en=0x1 st=0x1") != NULL);
    CHECK(sheng_disp_standby_format_row(&a, 2u, buf, sizeof buf) > 0u);
    CHECK(strstr(buf, "[disp dsi0] ver=0x20070000 ctrl=0x1f3") != NULL);
    CHECK(sheng_disp_standby_format_row(&a, 3u, buf, sizeof buf) > 0u);
    CHECK(strstr(buf, "[disp dsi1] ver=0x20070000 ctrl=0x1f3") != NULL);
    CHECK(sheng_disp_standby_format_row(&a, 4u, buf, sizeof buf) > 0u);
    CHECK(strstr(buf, "[disp pm] fsm=2 gated=1 slp=3 wk=2 dcs=10/0") != NULL);
    CHECK(strstr(buf, "dma=0xbab01000 cbcr=0x5ff") != NULL);
    CHECK(sheng_disp_standby_format_row(&a, 5u, buf, sizeof buf) > 0u);
    CHECK(strstr(buf, "[disp vblank]") != NULL);
    // Internal panel starvation and the clock that has to keep up with it.
    CHECK(sheng_disp_int_underruns(0u) == 0u);
    CHECK(sheng_disp_int_underruns(SHENG_DISP_MDP_IRQ_INTF0_UNDERRUN | SHENG_DISP_MDP_IRQ_INTF1_VSYNC) == 0u);
    CHECK(sheng_disp_int_underruns(SHENG_DISP_MDP_IRQ_INTF1_UNDERRUN) == 1u);
    CHECK(sheng_disp_int_underruns(SHENG_DISP_MDP_IRQ_INTF2_UNDERRUN) == 2u);
    CHECK(SHENG_DISP_MDP_IRQ_INTF1_UNDERRUN == (1u << 26) && SHENG_DISP_MDP_IRQ_INTF2_UNDERRUN == (1u << 28));
    // 19.2 MHz * (80 + 0x5000 / 65536) = 1542 MHz, divided by 3 (HID divider code 5) from PLL0: the 514 MHz of dispcc-sm8550.c.
    CHECK(sheng_disp_mdp_clk_khz(80u, 0x5000u, (1u << 8) | 5u) == 514000u);
    CHECK(sheng_disp_mdp_clk_khz(80u, 0x5000u, (1u << 8) | 1u) == 1542000u);
    CHECK(sheng_disp_mdp_clk_khz(0x440050u, 0x5000u, 0x105u) == 514000u);  // as read on the tablet: the calibration L is in the high half
    CHECK(sheng_disp_mdp_clk_khz(80u, 0x5000u, 0u) == 19200u);        // crystal
    CHECK(sheng_disp_mdp_clk_khz(80u, 0x5000u, (4u << 8) | 5u) == 0u); // a source this does not know
    CHECK(sheng_disp_mdp_clk_khz(0u, 0u, (1u << 8) | 5u) == 0u);
    {
        struct sheng_disp_standby_audit u;
        memset(&u, 0, sizeof u);
        u.int_underruns[0] = 7u; u.int_underruns[1] = 9u; u.mdp_rcg_cfg = 0x105u; u.pll0_l = 80u; u.pll0_alpha = 0x5000u;
        CHECK(sheng_disp_standby_format_row(&u, 6u, buf, sizeof buf) > 0u);
        CHECK(strstr(buf, "[disp underrun] i1=7 i2=9 mdp_khz=514000 cfg=0x105 l=0x50 a=0x5000") != NULL);
        CHECK(SHENG_DISP_STANDBY_DIAG_ROWS == 7);
    }
    CHECK(sheng_disp_standby_format_row(&a, SHENG_DISP_STANDBY_DIAG_ROWS, buf, sizeof buf) == 0u);

    // Tiny buffer must stay NUL-terminated and never overflow.
    char tiny[12];
    memset(tiny, 0x5a, sizeof tiny);
    const unsigned n = sheng_disp_standby_format_row(&a, 0u, tiny + 1, 8u);
    CHECK(n == 7u && tiny[0] == 0x5a && tiny[8] == '\0' && tiny[9] == 0x5a);
}

static void test_vblank_constants(void)
{
    CHECK(SHENG_DISP_MDSS_GIC_INTID == 115u);
    CHECK(SHENG_DISP_MDP_IRQ_INTF0_UNDERRUN == (1u << 24));
    CHECK(SHENG_DISP_MDP_IRQ_INTF0_VSYNC == (1u << 25));
    CHECK(SHENG_DISP_MDP_IRQ_INTF1_VSYNC == (1u << 27));
}

static void test_panel_init_recovery_and_late_frame_interleavings(void)
{
    // 1. Panel cold-init failure during wake must never mark the display AWAKE; bounded retries stay ASLEEP until MAX_TIMEOUTS.
    struct sheng_disp_exit_result r = sheng_disp_standby_after_exit(SHENG_DISP_ACTION_EXIT_CLKGATE, 0, 1, 0u);
    CHECK(r.next_state == SHENG_DISP_STATE_ASLEEP && r.next_consec_timeouts == 1u && r.need_retry == 1 && r.clear_wait_needed == 0);
    r = sheng_disp_standby_after_exit(SHENG_DISP_ACTION_EXIT_CLKGATE, 0, 1, 1u);
    CHECK(r.next_state == SHENG_DISP_STATE_ASLEEP && r.next_consec_timeouts == 2u && r.need_retry == 1 && r.clear_wait_needed == 0);
    // Recovery succeeds on retry #2 -> AWAKE, resets consec_timeouts, clears wait guard.
    r = sheng_disp_standby_after_exit(SHENG_DISP_ACTION_EXIT_CLKGATE, 1, 0, 2u);
    CHECK(r.next_state == SHENG_DISP_STATE_AWAKE && r.next_consec_timeouts == 0u && r.need_retry == 0 && r.clear_wait_needed == 1);
    // Exhausted retries (3rd consecutive failure) -> FAULTED (wakes waiters, stops retry loop).
    r = sheng_disp_standby_after_exit(SHENG_DISP_ACTION_EXIT_CLKGATE, 0, 1, 2u);
    CHECK(r.next_state == SHENG_DISP_STATE_FAULTED && r.next_consec_timeouts == 3u && r.need_retry == 0 && r.clear_wait_needed == 1);
    // Even if executeExitStandby returned ok=1 somehow while panel_needs_init=1, guard refuses AWAKE.
    r = sheng_disp_standby_after_exit(SHENG_DISP_ACTION_EXIT_SOFT, 1, 1, 0u);
    CHECK(r.next_state == SHENG_DISP_STATE_ASLEEP && r.need_retry == 1 && r.clear_wait_needed == 0);
    // Explicit ABORT_TO_AWAKE always enters FAULTED and clears wait guard.
    r = sheng_disp_standby_after_exit(SHENG_DISP_ACTION_ABORT_TO_AWAKE, 0, 1, 3u);
    CHECK(r.next_state == SHENG_DISP_STATE_FAULTED && r.need_retry == 0 && r.clear_wait_needed == 1);

    // 2. Interleaving A: sleep_quiesce sets inSystemSleep=1 while state==AWAKE; late lockscreen frame arrives before worker runs.
    // wait_awake_plan must return SKIP_FLIP without clearing inSystemSleep, so standby_plan still enters CLKGATE.
    int in_sys_sleep = 1, want_off = 0;
    uint32_t state = SHENG_DISP_STATE_AWAKE;
    CHECK(sheng_disp_wait_awake_plan(SHENG_DISP_MODE_CLKGATE, state, in_sys_sleep) == SHENG_DISP_WAIT_SKIP_FLIP);
    struct sheng_disp_standby_decision d = sheng_disp_standby_plan(SHENG_DISP_MODE_CLKGATE, state, want_off, in_sys_sleep, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_ENTER_CLKGATE && d.next_state == SHENG_DISP_STATE_SLEEPING);

    // 3. Interleaving B: worker is SLEEPING or ASLEEP with inSystemSleep=1; late lockscreen frame arrives.
    // wait_awake_plan returns SKIP_FLIP, inSystemSleep stays 1, standby_plan stays ASLEEP (no redundant wake + 2nd bias cut).
    state = SHENG_DISP_STATE_SLEEPING;
    CHECK(sheng_disp_wait_awake_plan(SHENG_DISP_MODE_CLKGATE, state, in_sys_sleep) == SHENG_DISP_WAIT_SKIP_FLIP);
    state = SHENG_DISP_STATE_ASLEEP;
    CHECK(sheng_disp_wait_awake_plan(SHENG_DISP_MODE_CLKGATE, state, in_sys_sleep) == SHENG_DISP_WAIT_SKIP_FLIP);
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_CLKGATE, state, want_off, in_sys_sleep, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_NONE && d.next_state == SHENG_DISP_STATE_ASLEEP);

    // 4. Explicit wake_async (WillNotSleep / HasPoweredOn) clears inSystemSleep=0; next frame wakes display cleanly.
    in_sys_sleep = 0;
    CHECK(sheng_disp_wait_awake_plan(SHENG_DISP_MODE_CLKGATE, state, in_sys_sleep) == SHENG_DISP_WAIT_WAKE);
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_CLKGATE, state, 0, in_sys_sleep, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_EXIT_CLKGATE && d.next_state == SHENG_DISP_STATE_WAKING);

    // 5. Normal screen-off (inSystemSleep=0): awake proceeds, asleep wakes; OFF/AUDIT/FAULTED always proceed.
    CHECK(sheng_disp_wait_awake_plan(SHENG_DISP_MODE_CLKGATE, SHENG_DISP_STATE_AWAKE, 0) == SHENG_DISP_WAIT_PROCEED);
    CHECK(sheng_disp_wait_awake_plan(SHENG_DISP_MODE_OFF, SHENG_DISP_STATE_AWAKE, 1) == SHENG_DISP_WAIT_PROCEED);
    CHECK(sheng_disp_wait_awake_plan(SHENG_DISP_MODE_CLKGATE, SHENG_DISP_STATE_FAULTED, 1) == SHENG_DISP_WAIT_PROCEED);
}

static void test_mmio_ready_and_ungate_failure_contract(void)
{
    const uint32_t gdsc_on = SHENG_DISP_CC_GDSC_PWR_ON;
    const uint32_t clk_on = SHENG_DISP_CC_CBCR_ENABLE;
    const uint32_t clk_off = SHENG_DISP_CC_CBCR_CLK_OFF;

    /* Blocker 1: DPU MMIO hardware readiness requires GDSC + AHB + MDP CBCR */
    CHECK(sheng_disp_dpu_mmio_hw_ready(gdsc_on, clk_on, clk_on) == 1);
    CHECK(sheng_disp_dpu_mmio_hw_ready(0u, clk_on, clk_on) == 0);
    CHECK(sheng_disp_dpu_mmio_hw_ready(gdsc_on, clk_off, clk_on) == 0);
    CHECK(sheng_disp_dpu_mmio_hw_ready(gdsc_on, clk_on, clk_off) == 0);
    CHECK(sheng_disp_dpu_mmio_hw_ready(gdsc_on, clk_on, 0u) == 0);

    /* Basic state combinations */
    CHECK(sheng_disp_mmio_ready_state(SHENG_DISP_STATE_AWAKE, 0, 0, 1u) == 1);
    CHECK(sheng_disp_mmio_ready_state(SHENG_DISP_STATE_FAULTED, 0, 0, 1u) == 1);
    CHECK(sheng_disp_mmio_ready_state(SHENG_DISP_STATE_AWAKE, 1, 0, 1u) == 0);
    CHECK(sheng_disp_mmio_ready_state(SHENG_DISP_STATE_AWAKE, 0, 1, 1u) == 0);
    CHECK(sheng_disp_mmio_ready_state(SHENG_DISP_STATE_AWAKE, 0, 0, 0u) == 0);
    CHECK(sheng_disp_mmio_ready_state(SHENG_DISP_STATE_SLEEPING, 0, 0, 1u) == 0);
    CHECK(sheng_disp_mmio_ready_state(SHENG_DISP_STATE_ASLEEP, 0, 0, 1u) == 0);
    CHECK(sheng_disp_mmio_ready_state(SHENG_DISP_STATE_WAKING, 0, 0, 1u) == 0);
    CHECK(sheng_disp_mmio_ready_state(SHENG_DISP_STATE_ASLEEP, 0, 1, 1u) == 0);
    CHECK(sheng_disp_mmio_ready_state(SHENG_DISP_STATE_WAKING, 0, 1, 1u) == 0);

    /* Blocker 2: ungate failure (clocks_gated=1, panel_needs_init=0) must retry and NEVER clear wait_needed */
    struct sheng_disp_exit_result er = sheng_disp_standby_after_exit_ex(
        SHENG_DISP_ACTION_EXIT_CLKGATE, 0, 0, 1, 0u);
    CHECK(er.next_state == SHENG_DISP_STATE_ASLEEP);
    CHECK(er.need_retry == 1);
    CHECK(er.clear_wait_needed == 0);
    CHECK(sheng_disp_mmio_ready_state(er.next_state, 0, 1, 1u) == 0);

    /* Exhausted ungate retries enter FAULTED but still keep clear_wait_needed=0 and mmio_ready=0 */
    er = sheng_disp_standby_after_exit_ex(
        SHENG_DISP_ACTION_EXIT_CLKGATE, 0, 0, 1, SHENG_DISP_STANDBY_MAX_TIMEOUTS - 1u);
    CHECK(er.next_state == SHENG_DISP_STATE_FAULTED);
    CHECK(er.clear_wait_needed == 0);
    CHECK(sheng_disp_mmio_ready_state(er.next_state, 0, 1, 1u) == 0);

    /* Full AWAKE -> SLEEPING -> ASLEEP -> async wake window -> WAKING -> AWAKE sequence */
    uint32_t st = SHENG_DISP_STATE_AWAKE;
    CHECK(sheng_disp_mmio_ready_state(st, 0, 0, 1u) == 1);
    struct sheng_disp_standby_decision d = sheng_disp_standby_plan(SHENG_DISP_MODE_CLKGATE, st, 0, 1, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_ENTER_CLKGATE);
    st = d.next_state;
    CHECK(sheng_disp_mmio_ready_state(st, 1, 0, 1u) == 0);
    st = SHENG_DISP_STATE_ASLEEP;
    CHECK(sheng_disp_mmio_ready_state(st, 1, 1, 0u) == 0);
    /* Async wake window: in_system_sleep cleared to 0, but worker has not yet restored clocks */
    CHECK(sheng_disp_mmio_ready_state(st, 0, 1, 0u) == 0);
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_CLKGATE, st, 0, 0, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_EXIT_CLKGATE && d.next_state == SHENG_DISP_STATE_WAKING);
    st = d.next_state;
    CHECK(sheng_disp_mmio_ready_state(st, 0, 1, 0u) == 0);
    /* Partial wake failure (ok=0, clocks ungated) must NOT publish mmio_ready=1 */
    er = sheng_disp_standby_after_exit_ex(d.action, 0, 0, 0, 0u);
    CHECK(sheng_disp_mmio_ready_state(er.next_state, 0, 0, 0u) == 0);
    /* Full clean wake restores AWAKE + mmio_ready=1 */
    er = sheng_disp_standby_after_exit_ex(d.action, 1, 0, 0, 0u);
    CHECK(er.next_state == SHENG_DISP_STATE_AWAKE && er.clear_wait_needed == 1);
    CHECK(sheng_disp_mmio_ready_state(er.next_state, 0, 0, 1u) == 1);

    /* Important 4: FAULTED during sleep recovers mmio_ready=1 once sleep clears if clocks are healthy */
    CHECK(sheng_disp_mmio_ready_state(SHENG_DISP_STATE_FAULTED, 1, 0, 1u) == 0);
    CHECK(sheng_disp_mmio_ready_state(SHENG_DISP_STATE_FAULTED, 0, 0, 1u) == 1);

    /* R7 Blocker 2: SLEEPING/WAKING/ASLEEP must NEVER return PROCEED when mode is downgraded to OFF/AUDIT */
    CHECK(sheng_disp_wait_awake_plan(SHENG_DISP_MODE_OFF, SHENG_DISP_STATE_SLEEPING, 0) == SHENG_DISP_WAIT_WAKE);
    CHECK(sheng_disp_wait_awake_plan(SHENG_DISP_MODE_AUDIT, SHENG_DISP_STATE_SLEEPING, 0) == SHENG_DISP_WAIT_WAKE);
    CHECK(sheng_disp_wait_awake_plan(SHENG_DISP_MODE_OFF, SHENG_DISP_STATE_SLEEPING, 1) == SHENG_DISP_WAIT_SKIP_FLIP);
    CHECK(sheng_disp_wait_awake_plan(SHENG_DISP_MODE_OFF, SHENG_DISP_STATE_WAKING, 0) == SHENG_DISP_WAIT_WAKE);
    CHECK(sheng_disp_wait_awake_plan(SHENG_DISP_MODE_OFF, SHENG_DISP_STATE_ASLEEP, 0) == SHENG_DISP_WAIT_WAKE);
    CHECK(sheng_disp_wait_awake_plan(SHENG_DISP_MODE_OFF, SHENG_DISP_STATE_AWAKE, 0) == SHENG_DISP_WAIT_PROCEED);

    /* R7 Important 3: partial wake failure (ok=0, clocks ungated, panel_needs_init=0) retries cleanly and never strands mmio_ready=0 */
    er = sheng_disp_standby_after_exit_ex(SHENG_DISP_ACTION_EXIT_CLKGATE, 0, 0, 0, 0u);
    CHECK(er.next_state == SHENG_DISP_STATE_ASLEEP && er.need_retry == 1 && er.clear_wait_needed == 0);
    CHECK(sheng_disp_sync_readiness(er.next_state, 0, 0, 1u, 0).mmio_ready == 0);
    /* After exhausting MAX_TIMEOUTS with ungated clocks and passing audit, FAULTED publishes mmio_ready=1 so flips stay consistent */
    er = sheng_disp_standby_after_exit_ex(SHENG_DISP_ACTION_EXIT_CLKGATE, 0, 0, 0, SHENG_DISP_STANDBY_MAX_TIMEOUTS - 1u);
    CHECK(er.next_state == SHENG_DISP_STATE_FAULTED && er.need_retry == 0 && er.clear_wait_needed == 1);
    CHECK(sheng_disp_sync_readiness(er.next_state, 0, 0, 1u, 0).mmio_ready == 1);
    /* If clocks are STILL gated or audit fails, FAULTED publishes mmio_ready=0 */
    CHECK(sheng_disp_sync_readiness(SHENG_DISP_STATE_FAULTED, 0, 1, 1u, 0).mmio_ready == 0);
    CHECK(sheng_disp_sync_readiness(SHENG_DISP_STATE_FAULTED, 0, 0, 0u, 0).mmio_ready == 0);

    /* R8 Important 5: gated FAULTED reset routed to ASLEEP during system sleep (mode=OFF/AUDIT) MUST defer wake until wake_async */
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_OFF, SHENG_DISP_STATE_ASLEEP, 0, 1, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_NONE && d.next_state == SHENG_DISP_STATE_ASLEEP);
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_AUDIT, SHENG_DISP_STATE_ASLEEP, 0, 1, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_NONE && d.next_state == SHENG_DISP_STATE_ASLEEP);
    /* Once wake_async() clears in_system_sleep=0, mode=OFF/AUDIT cleanly triggers EXIT_CLKGATE recovery */
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_OFF, SHENG_DISP_STATE_ASLEEP, 0, 0, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_EXIT_CLKGATE && d.next_state == SHENG_DISP_STATE_WAKING);

    /* R8 Important 6: SLEEPING -> downgrade OFF -> completes to ASLEEP -> ungate fails -> stays protected */
    CHECK(sheng_disp_wait_awake_plan(SHENG_DISP_MODE_OFF, SHENG_DISP_STATE_SLEEPING, 0) == SHENG_DISP_WAIT_WAKE);
    d = sheng_disp_standby_plan(SHENG_DISP_MODE_OFF, SHENG_DISP_STATE_ASLEEP, 0, 0, 0u);
    CHECK(d.action == SHENG_DISP_ACTION_EXIT_CLKGATE && d.next_state == SHENG_DISP_STATE_WAKING);
    er = sheng_disp_standby_after_exit_ex(d.action, 0, 0, 1, 0u);
    CHECK(er.next_state == SHENG_DISP_STATE_ASLEEP && er.need_retry == 1 && er.clear_wait_needed == 0);
    CHECK(sheng_disp_sync_readiness(er.next_state, 0, 1, 0u, 0).mmio_ready == 0);

    /* ---- Round 9 sequential-event tests tracking state, clocksGated, scanout/panel confirmation, waitNeeded, mmioReady ---- */

    /* R9.1 (Blocker 1): INTF partial start + rollback INTF stop timeout -> rollback_confirmed=0:
     * MUST NOT publish ASLEEP, keeps scanoutActive=1, blocks bias-cut/clock-gate in sleep_quiesce,
     * and allows a subsequent notify(true) to plan ENTER_CLKGATE to retry the real stop. */
    {
        uint32_t state = SHENG_DISP_STATE_WAKING;
        int clocks_gated = 0, scanout_active = 1, panel_quiesced = 0;
        int rb_ok = sheng_disp_exit_rollback_confirmed(0, 0);
        CHECK(rb_ok == 0);
        struct sheng_disp_exit_result er9 = sheng_disp_standby_after_exit_r9(
            SHENG_DISP_ACTION_EXIT_CLKGATE, 0, 0, clocks_gated, rb_ok, 0u);
        state = er9.next_state;
        CHECK(state == SHENG_DISP_STATE_RECOVERY_PENDING && er9.need_retry && er9.next_consec_timeouts == 1u && er9.clear_wait_needed == 0);
        CHECK(sheng_disp_sleep_quiesce_can_power_off(state, scanout_active, panel_quiesced) == 0);
        struct sheng_disp_standby_decision d9 = sheng_disp_standby_plan(SHENG_DISP_MODE_CLKGATE, state, 1, 0, er9.next_consec_timeouts);
        CHECK(d9.action == SHENG_DISP_ACTION_ENTER_CLKGATE && d9.next_state == SHENG_DISP_STATE_SLEEPING);
    }

    /* R9.2 (Important 2): Dual SLEEP_OUT partial success + rollback DCS failure -> intf_stopped=1, panel_quiesced=0:
     * rollback_confirmed=0 -> MUST NOT publish bias-cut-permitting ASLEEP. */
    {
        int rb_ok = sheng_disp_exit_rollback_confirmed(1, 0);
        CHECK(rb_ok == 0);
        struct sheng_disp_exit_result er9 = sheng_disp_standby_after_exit_r9(
            SHENG_DISP_ACTION_EXIT_SOFT, 0, 0, 0, rb_ok, 0u);
        CHECK(er9.next_state == SHENG_DISP_STATE_RECOVERY_PENDING && er9.need_retry && er9.clear_wait_needed == 0);
        CHECK(sheng_disp_sleep_quiesce_can_power_off(er9.next_state, 0, 0) == 0);
        int rb_good = sheng_disp_exit_rollback_confirmed(1, 1);
        CHECK(rb_good == 1);
        struct sheng_disp_exit_result er9_ok = sheng_disp_standby_after_exit_r9(
            SHENG_DISP_ACTION_EXIT_SOFT, 0, 0, 0, rb_good, 0u);
        CHECK(er9_ok.next_state == SHENG_DISP_STATE_ASLEEP && er9_ok.need_retry == 1 && er9_ok.clear_wait_needed == 0);
        CHECK(sheng_disp_sleep_quiesce_can_power_off(er9_ok.next_state, 0, 1) == 1);
    }

    /* R9.3 (Important 3): First audit failure / diag row 0 fault / hardware recovery:
     * audit failure revokes mmio_ready AND sets wait_needed=1; recovery restores both consistently. */
    {
        struct sheng_disp_readiness_sync rs = sheng_disp_sync_readiness(SHENG_DISP_STATE_AWAKE, 0, 0, 1u, 0);
        CHECK(rs.mmio_ready == 1u && rs.wait_needed == 0u);
        rs = sheng_disp_sync_readiness(SHENG_DISP_STATE_AWAKE, 0, 0, 0u, 0);
        CHECK(rs.mmio_ready == 0u && rs.wait_needed == 1u);
        rs = sheng_disp_sync_readiness(SHENG_DISP_STATE_AWAKE, 0, 0, 1u, 0);
        CHECK(rs.mmio_ready == 1u && rs.wait_needed == 0u);
        rs = sheng_disp_sync_readiness(SHENG_DISP_STATE_AWAKE, 0, 0, 1u, 1);
        CHECK(rs.mmio_ready == 1u && rs.wait_needed == 1u);
        /* Wake-state helper: distinguishes NONE, ACTIVE, READY, and CANCEL. */
        CHECK(sheng_disp_wake_state(SHENG_DISP_STATE_AWAKE, 0, 0, 1u, 1) == SHENG_DISP_WAKE_READY);
        CHECK(sheng_disp_wake_state(SHENG_DISP_STATE_AWAKE, 0, 0, 0u, 1) == SHENG_DISP_WAKE_NONE);
        CHECK(sheng_disp_wake_state(SHENG_DISP_STATE_AWAKE, 0, 0, 1u, 0) == SHENG_DISP_WAKE_NONE);
        CHECK(sheng_disp_wake_state(SHENG_DISP_STATE_SLEEPING, 0, 0, 0u, 1) == SHENG_DISP_WAKE_CANCEL);
        CHECK(sheng_disp_wake_state(SHENG_DISP_STATE_FAULTED, 0, 0, 0u, 1) == SHENG_DISP_WAKE_CANCEL);
        CHECK(sheng_disp_wake_state(SHENG_DISP_STATE_ASLEEP, 0, 0, 0u, 1) == SHENG_DISP_WAKE_ACTIVE);
        CHECK(sheng_disp_wake_state(SHENG_DISP_STATE_WAKING, 0, 0, 0u, 1) == SHENG_DISP_WAKE_ACTIVE);
        CHECK(sheng_disp_wake_state(SHENG_DISP_STATE_RECOVERY_PENDING, 0, 0, 0u, 1) == SHENG_DISP_WAKE_ACTIVE);
        CHECK(sheng_disp_wake_state(SHENG_DISP_STATE_ASLEEP, 0, 0, 0u, 0) == SHENG_DISP_WAKE_NONE);
        CHECK(sheng_disp_wake_state(SHENG_DISP_STATE_ASLEEP, 1, 0, 0u, 1) == SHENG_DISP_WAKE_CANCEL);
        CHECK(sheng_disp_wake_state(SHENG_DISP_STATE_WAKING, 1, 0, 0u, 1) == SHENG_DISP_WAKE_CANCEL);
        CHECK(sheng_disp_wake_state(SHENG_DISP_STATE_ASLEEP, 0, 1, 0u, 1) == SHENG_DISP_WAKE_CANCEL);
        CHECK(sheng_disp_wake_state(SHENG_DISP_STATE_WAKING, 0, 1, 0u, 1) == SHENG_DISP_WAKE_CANCEL);
        CHECK(sheng_disp_wake_state(SHENG_DISP_STATE_ASLEEP, 0, 0, 1u, 1) == SHENG_DISP_WAKE_NONE);
    }

    /* R9.4 (Important 5): Ungated FAULTED after DISP_CC hw-check exhausts retries while scanout_active=0 ->
     * sysctl fault reset MUST route through ASLEEP (need_worker_restore=1, wait_needed=1, mmio_ready_clear=1)
     * so the worker restores DSI/INTF/VBlank before AWAKE! */
    {
        struct sheng_disp_fault_reset_decision fr = sheng_disp_fault_reset_plan(0, 0, 0);
        CHECK(fr.need_worker_restore == 1 && fr.next_state == SHENG_DISP_STATE_ASLEEP &&
              fr.clear_want_off == 1 && fr.wait_needed == 1u && fr.mmio_ready_clear == 1u);
        struct sheng_disp_standby_decision d9 = sheng_disp_standby_plan(SHENG_DISP_MODE_SOFT, fr.next_state, 0, 0, 0u);
        CHECK(d9.action == SHENG_DISP_ACTION_EXIT_SOFT && d9.next_state == SHENG_DISP_STATE_WAKING);
        struct sheng_disp_exit_result er9 = sheng_disp_standby_after_exit_r9(d9.action, 1, 0, 0, 1, 0u);
        CHECK(er9.next_state == SHENG_DISP_STATE_AWAKE && er9.clear_wait_needed == 1);
        fr = sheng_disp_fault_reset_plan(1, 0, 0);
        CHECK(fr.need_worker_restore == 1 && fr.next_state == SHENG_DISP_STATE_ASLEEP && fr.wait_needed == 1u && fr.mmio_ready_clear == 1u);
        fr = sheng_disp_fault_reset_plan(0, 1, 0);
        CHECK(fr.need_worker_restore == 0 && fr.next_state == SHENG_DISP_STATE_AWAKE);
    }
}

static void test_recovery_targets(void)
{
    CHECK(!sheng_disp_sleep_quiesce_can_power_off(SHENG_DISP_STATE_ASLEEP, 1, 1));
    CHECK(!sheng_disp_sleep_quiesce_can_power_off(SHENG_DISP_STATE_ASLEEP, 0, 0));
    CHECK(sheng_disp_allow_null_state(kDispInitNotRequested));
    CHECK(!sheng_disp_allow_null_state(kDispInitInitializing));
    CHECK(!sheng_disp_allow_null_state(kDispInitFailed));
    CHECK(!sheng_disp_allow_null_state(kDispInitReady));

    struct sheng_disp_fault_reset_decision reset = sheng_disp_fault_reset_plan(0, 1, 1);
    CHECK(reset.next_state == SHENG_DISP_STATE_RECOVERY_PENDING && reset.need_worker_restore);
    CHECK(sheng_disp_fault_reset_plan(1, 1, 0).next_state == SHENG_DISP_STATE_RECOVERY_PENDING);
    for (uint32_t mode = 0; mode <= SHENG_DISP_MODE_MAX; ++mode) {
        uint32_t failures = 0;
        while (failures < SHENG_DISP_STANDBY_MAX_TIMEOUTS) {
            const uint32_t state = SHENG_DISP_STATE_RECOVERY_PENDING;
            CHECK(!sheng_disp_sleep_quiesce_can_power_off(state, 0, 1));
            CHECK(sheng_disp_wait_awake_plan(mode, state, 0) == SHENG_DISP_WAIT_WAKE);
            CHECK(sheng_disp_wait_awake_plan(mode, state, 1) == SHENG_DISP_WAIT_SKIP_FLIP);
            struct sheng_disp_readiness_sync rs = sheng_disp_sync_readiness(state, 0, 0, 1, 0);
            CHECK(!rs.mmio_ready && rs.wait_needed);
            struct sheng_disp_standby_decision d = sheng_disp_standby_plan(mode, state, 1, 1, failures);
            if (mode < SHENG_DISP_MODE_SOFT) CHECK(d.action == SHENG_DISP_ACTION_NONE);
            else CHECK(d.next_state == SHENG_DISP_STATE_SLEEPING);
            d = sheng_disp_standby_plan(mode, state, 0, 0, failures);
            CHECK(d.next_state == SHENG_DISP_STATE_WAKING);
            struct sheng_disp_exit_result er = sheng_disp_standby_after_exit_r9(d.action, 0, 0, 0, 0, failures);
            CHECK(er.next_consec_timeouts == failures + 1u);
            ++failures;
            if (failures == SHENG_DISP_STANDBY_MAX_TIMEOUTS)
                CHECK(!er.need_retry && er.next_state == SHENG_DISP_STATE_FAULTED);
            else CHECK(er.need_retry && er.next_state == state);
        }
    }
}

#ifdef SHENG_TEST_STANDBY_RUNTIME
// Run the production wake, rollback, wait, control and diagnostic paths with
// independent timing engines. A disable write need not clear ACTIVE.
#include <atomic>
#include <mutex>
#include <thread>
using IOLock = int;
using IOSimpleLock = std::mutex;
using IOInterruptState = unsigned;
static IOSimpleLock irqLock;
static thread_local bool holdingIrqLock;
static std::atomic<bool> draining, captured, resumeIsr;
static IOInterruptState IOSimpleLockLockDisableInterrupt(IOSimpleLock *lock) {
    CHECK(lock == &irqLock && !holdingIrqLock);
    lock->lock();
    holdingIrqLock = true;
    return 7;
}
static void IOSimpleLockUnlockEnableInterrupt(IOSimpleLock *lock, IOInterruptState state) {
    CHECK(lock == &irqLock && holdingIrqLock && state == 7);
    holdingIrqLock = false;
    lock->unlock();
}
using IOMemoryMap = int;
using IOBufferMemoryDescriptor = int;
using event_t = void *;
static volatile uint32_t sheng_system_sleeping;
static bool cold, failCold, stallStart, suspended;
static uint32_t timing[2], stuck, frame, initCalls, failDcs;
static uint64_t now;
static void IOLockLock(IOLock *) {}
static void IOLockUnlock(IOLock *) {}
static void thread_wakeup(event_t) {}
static void assert_wait_deadline(event_t, int, uint64_t) {}
static void thread_block(int) { now += 5000; }
enum { THREAD_UNINT, THREAD_CONTINUE_NULL, NSEC_PER_MSEC = 1 };
static void nanoseconds_to_absolutetime(uint64_t n, uint64_t *t) { *t = n; }
static uint64_t mach_absolute_time() { return now; }
static uint64_t mach_continuous_time() { return now + 17; }
static uint64_t elapsedUs(uint64_t) { return 0; }
static void IOLog(const char *, ...) {}
static void IOSleep(unsigned ms) {
    if (captured) {
        if (holdingIrqLock) abort();
        draining = true;
        std::this_thread::yield();
    } else {
        CHECK(!holdingIrqLock);
        now += ms;
    }
}
static void IODelay(unsigned) { CHECK(!holdingIrqLock); }
static int sheng_panel_power_needs_init() { return cold; }
static unsigned biasCuts, clockGates;
static int sheng_panel_power_wanted(int) { return 1; }
static int sheng_panel_power_off() {
    CHECK(!timing[0] && !timing[1]);
    ++biasCuts;
    return 0;
}
bool sheng_dp_dpu_is_active(void) __attribute__((weak_import));
bool sheng_dp_dpu_is_active(void) { return false; }
void sheng_touch_post_display_wake(void) {}
static int panelSend;
#include "standby-state.inc"
static constexpr uintptr_t kIrqMdss = 0x1000, kIrqMdp = 0x2000;
static uint32_t irqStatus, irqEnable, irqIo, deliveries;
static uint32_t rd32(uintptr_t base, uint32_t reg) {
    if (base == kIrqMdss || base == kIrqMdp) {
        CHECK(holdingIrqLock && gState->irqRegsAccessible && !isClocksGated(gState));
        ++irqIo;
        if (base == kIrqMdss) return SHENG_DISP_MDSS_INTR_MDP;
        return reg == SHENG_DISP_MDP_INTR_STATUS ? irqStatus : irqEnable;
    }
    if (reg == SHENG_DISP_CC_PCLK0_CBCR) return clockGates ? SHENG_DISP_CC_CBCR_CLK_OFF : SHENG_DISP_CC_CBCR_ENABLE;
    if (reg == SHENG_DISP_CC_MDSS_GDSC) return SHENG_DISP_CC_GDSC_PWR_ON;
    if (reg == SHENG_DISP_CC_MDP_CBCR) return SHENG_DISP_CC_CBCR_ENABLE;
    if (reg == SHENG_DISP_INTF1_OFF + SHENG_DISP_INTF_STATUS) return timing[0];
    if (reg == SHENG_DISP_INTF2_OFF + SHENG_DISP_INTF_STATUS) return timing[1];
    if (reg == SHENG_DISP_INTF1_OFF + SHENG_DISP_INTF_FRAME_COUNT && !stallStart) return ++frame;
    return 0;
}
static void wr32(uintptr_t base, uint32_t reg, uint32_t val) {
    if (base == kIrqMdp) {
        CHECK(holdingIrqLock && gState->irqRegsAccessible && !isClocksGated(gState));
        ++irqIo;
        if (reg == SHENG_DISP_MDP_INTR_CLEAR) irqStatus &= ~val;
        else if (reg == SHENG_DISP_MDP_INTR_EN) irqEnable = val;
        else CHECK(0);
        return;
    }
    if (reg == SHENG_DISP_CC_PCLK0_CBCR) {
        CHECK(!holdingIrqLock && !timing[0] && !timing[1] && isPanelQuiesced(gState));
        CHECK(isClocksGated(gState) && !sheng_display_standby_mmio_ready());
        ++clockGates;
    }
    for (unsigned i = 0; i < 2; ++i) {
        if (reg == (i ? SHENG_DISP_INTF2_OFF : SHENG_DISP_INTF1_OFF) + SHENG_DISP_INTF_TIMING_EN &&
            (val || !(stuck & (1u << i)))) timing[i] = val;
    }
}
static unsigned spiAttempts;
int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
int armcpu_spi_attach(uint32_t id, bool edge, void (*handler)(void *), void *ctx, uint32_t *, uint64_t *) {
    CHECK(!holdingIrqLock && id == SHENG_DISP_MDSS_GIC_INTID && !edge && handler && ctx == gState);
    CHECK(!irqEnable && !irqStatus);
    ++spiAttempts;
    return 0;
}
#include "standby-irqs.inc"
static void sampleAuditLocked(StandbyState *st) {
    st->audit.mmio_ready = 1;
    auditIrqAccess(st, true);
}
static bool captureBaselineIfNeeded(StandbyState *) { return true; }
static void restoreDsiVideoRegs(StandbyState *) {}
static void vblankSuspend(StandbyState *) { suspended = true; }
static void vblankResume(StandbyState *) { suspended = false; }
static bool ungateDispCcClocks(StandbyState *st) { setClocksGated(st, false); return true; }
static void dsiSwReset(StandbyState *, unsigned) {}
static void setupDsiLpCmd(StandbyState *) { CHECK(!timing[0] && !timing[1]); }
static int sheng_panel_power_on(int, StandbyState *) {
    CHECK(!timing[0] && !timing[1]);
    ++initCalls;
    cold = failCold;
    return cold ? -1 : 0;
}
static bool sendDualDsiDcsShort(StandbyState *, unsigned cmd, bool) {
    return !(failDcs & (1u << (cmd & 15u)));
}
#include "standby-runtime.inc"

static void test_deferred_spi_and_dp_clock(void) {
    StandbyState st{};
    gState = &st;
    st.vblankLock = &irqLock;
    st.mdss.va = kIrqMdss;
    st.mdp.va = kIrqMdp;
    st.irqRequested = true;
    st.panelQuiesced = 1;
    const unsigned before = irqIo;
    auditIrqAccess(&st, false);
    unsigned calls = 0;
    sheng_ext_vblank_register([](uint64_t, uint64_t, void *ctx) { ++*static_cast<unsigned *>(ctx); }, &calls);
    sheng_ext_vblank_enable(true);
    CHECK(!spiAttempts && irqIo == before && st.extVblankWanted && !sheng_display_standby_acquire_ext_clock());
    irqStatus = irqEnable = kDisplayIrqBits;
    auditIrqAccess(&st, true);
    auditIrqAccess(&st, true);
    CHECK(spiAttempts == 1 && st.extIrqReady && irqEnable == kExtIrqBits);
    irqStatus = SHENG_DISP_MDP_IRQ_INTF0_VSYNC;
    mdssVblankIrq(&st);
    CHECK(calls == 1);
    sheng_ext_vblank_register(nullptr, &calls);

    // DP wins the race before publishing dpuActiveFlag. The gate cannot pass.
    gMmioReady = 1;
    CHECK(sheng_display_standby_acquire_ext_clock());
    CHECK(!gateDispCcClocks(&st) && !isClocksGated(&st) && st.irqRegsAccessible);
    CHECK(!sheng_display_standby_acquire_ext_clock());
    sheng_display_standby_release_ext_clock();
    CHECK(gateDispCcClocks(&st) && isClocksGated(&st));
    gMmioReady = 1;
    CHECK(!sheng_display_standby_acquire_ext_clock());
    setClocksGated(&st, false);
    auditIrqAccess(&st, true);
    CHECK(sheng_display_standby_acquire_ext_clock() && spiAttempts == 1);
    sheng_display_standby_release_ext_clock();
    irqEnable = 0;
    gState = nullptr;
}

static void test_vblank_irq(void) {
    StandbyState st{};
    gState = &st;
    st.mode = SHENG_DISP_MODE_CLKGATE;
    st.mdss.va = kIrqMdss;
    st.mdp.va = kIrqMdp;
    st.vblankLock = &irqLock;
    st.savedCbcrMask = st.panelQuiesced = 1;
    st.vblankEnabled = st.extIrqReady = true;
    st.extVblankWanted = 1;
    st.irqRegsAccessible = true;
    st.extUnderrunCount = 64;
    irqStatus = SHENG_DISP_MDP_IRQ_INTF1_VSYNC | SHENG_DISP_MDP_IRQ_INTF0_VSYNC |
                SHENG_DISP_MDP_IRQ_INTF0_UNDERRUN | SHENG_DISP_MDP_IRQ_INTF1_UNDERRUN;
    irqEnable = SHENG_DISP_MDP_IRQ_INTF0_UNDERRUN;
    CHECK(sheng_dpu_vblank_register([](void *ctx) {
        CHECK(!holdingIrqLock && ctx == gState && !irqStatus && !irqEnable);
        CHECK(gState->intUnderruns[0] == 1 && gState->extUnderrunCount == 65);
        ++deliveries;
        CHECK(gateDispCcClocks(gState)); // no IRQ MMIO may follow this callback
    }, &st) == 0);
    sheng_ext_vblank_register([](uint64_t abs, uint64_t cont, void *ctx) {
        CHECK(!holdingIrqLock && ctx == gState && deliveries == 1 && isClocksGated(gState));
        CHECK(abs == now && cont == now + 17);
        ++deliveries;
    }, &st);
    sheng_system_sleeping = 0;
    gMmioReady = 1;
    auditIrqAccess(&st, false); // Hardware audit failed despite stale panel readiness.
    mdssVblankIrq(&st);
    CHECK(!irqIo && !deliveries && !holdingIrqLock);
    st.irqRegsAccessible = true;
    mdssVblankIrq(&st);
    CHECK(deliveries == 2 && st.vblankIrqs == 1 && st.extVblankCount == 1);
    const auto accesses = irqIo;
    gMmioReady = 1; // stale readiness cannot override the clock guard
    mdssVblankIrq(&st);
    CHECK(irqIo == accesses && !holdingIrqLock);
    setClocksGated(&st, false);
    auditIrqAccess(&st, true);
    st.vblankSpurious = 50001;
    irqEnable = SHENG_DISP_MDP_IRQ_INTF1_VSYNC;
    mdssVblankIrq(&st);
    CHECK(st.vblankFaulted && !irqEnable && !holdingIrqLock);
    gState = nullptr;
}

struct ShengExternalDisplay {
    struct Timer {
        void setTimeoutUS(unsigned us) {
            CHECK(!holdingIrqLock && us == 1);
            ++deliveries;
        }
    };
    Timer *vblankTimer = new Timer;
    uint64_t hwVblankAbs = 0, hwVblankCont = 0;
    uint32_t hwVblankSeq = 0;
#include "ext-isr.inc"
};

static void test_external_irq_lifetime(void) {
    StandbyState st{};
    gState = &st;
    st.mdss.va = kIrqMdss;
    st.mdp.va = kIrqMdp;
    st.vblankLock = &irqLock;
    st.vblankEnabled = st.extIrqReady = st.irqRegsAccessible = true;
    st.panelQuiesced = 1;
    auto *display = new ShengExternalDisplay;
    sheng_ext_vblank_register(ShengExternalDisplay::extVblankIsr, display);
    sheng_ext_vblank_enable(true);
    st.vblankSuspended = 1;
    st.state = SHENG_DISP_STATE_ASLEEP;
    CHECK(!syncMmioReadyLocked(&st, true));
    irqStatus = kExtIrqBits;
    mdssVblankIrq(&st);
    CHECK(!irqStatus && st.extUnderrunCount == 1 && display->hwVblankSeq == 1);
    CHECK(!st.extVblankInFlight && !st.vblankIrqs && !sheng_display_standby_mmio_ready());

    // System sleep masks both sources. A wake with the panel still off
    // must rearm the external source without publishing panel readiness.
    IOLock lock = 0;
    st.lock = &lock;
    st.active = true;
    irqStatus = kExtIrqBits;
    sheng_display_standby_sleep_quiesce();
    CHECK(!irqEnable && !irqStatus && !st.irqRegsAccessible);
    sheng_display_standby_wake_async();
    CHECK(irqEnable == kExtIrqBits && !sheng_display_standby_mmio_ready());

    // Pause after capture but before the external timer is touched. The stop
    // thread must detach the callback, then wait without owning the IRQ lock.
    st.vblankSuspended = 0;
    gMmioReady = 1;
    CHECK(sheng_dpu_vblank_register([](void *) {
        captured = true;
        while (!resumeIsr) std::this_thread::yield();
    }, nullptr) == 0);
    irqStatus = kDisplayIrqBits;
    std::thread irq([&] { mdssVblankIrq(&st); });
    while (!captured) std::this_thread::yield();
    std::atomic<bool> stopped{false};
    std::thread stop([&] {
        sheng_ext_vblank_register(nullptr, display);
        CHECK(display->hwVblankSeq == 2);
        delete display->vblankTimer;
        delete display;
        stopped = true;
    });
    while (!draining && !stopped) std::this_thread::yield();
    CHECK(!stopped && !st.extVblankCb && !st.extVblankCtx);
    irqStatus = SHENG_DISP_MDP_IRQ_INTF0_VSYNC;
    mdssVblankIrq(&st);
    CHECK(!irqStatus && display->hwVblankSeq == 1);
    resumeIsr = true;
    irq.join();
    stop.join();
    captured = false;
    CHECK(stopped && !st.extVblankInFlight);
    irqStatus = kExtIrqBits;
    CHECK(gateDispCcClocks(&st));
    CHECK(!irqStatus && !irqEnable && !st.irqRegsAccessible);
    const auto accesses = irqIo;
    sheng_ext_vblank_enable(true);
    mdssVblankIrq(&st);
    CHECK(irqIo == accesses);
    setClocksGated(&st, false);
    auditIrqAccess(&st, true);
    CHECK(irqEnable == kExtIrqBits);
    gState = nullptr;
}

static void attempt_wake(StandbyState *st) {
    auto d = sheng_disp_standby_plan(st->mode, st->state, st->wantOff, 0, st->audit.consec_timeouts);
    CHECK(d.next_state == SHENG_DISP_STATE_WAKING);
    st->state = d.next_state;
    bool confirmed = false;
    const bool ok = executeExitStandby(st, st->audit.consec_timeouts + 1 >= SHENG_DISP_STANDBY_MAX_TIMEOUTS, &confirmed);
    auto r = sheng_disp_standby_after_exit_r9(d.action, ok, cold, isClocksGated(st), confirmed, st->audit.consec_timeouts);
    st->restoreFailed = !ok;
    st->audit.consec_timeouts = r.next_consec_timeouts;
    st->state = r.next_state;
    sampleAuditLocked(st);
    syncMmioReadyLocked(st, true);
}
static void check_blocked(StandbyState *st) {
    CHECK(st->state == SHENG_DISP_STATE_RECOVERY_PENDING && gStandbyWaitNeeded);
    CHECK(!sheng_display_standby_mmio_ready() && !sheng_display_standby_wait_awake());
    char row[256];
    CHECK(sheng_display_standby_diag_row(0, row, sizeof row));
    CHECK(!sheng_display_standby_mmio_ready() && gStandbyWaitNeeded && !standbyWaitAwakeSlow());
    CHECK(!sheng_disp_sleep_quiesce_can_power_off(st->state, isScanoutActive(st), isPanelQuiesced(st)));
}
static void test_runtime_recovery(void) {
    gState = nullptr;
    gInitState = kDispInitNotRequested;
    CHECK(standbyWaitAwakeSlow() && sheng_display_standby_wait_awake());
    // Before the initial guard stores become visible, old fast-path values
    // must not let a waiter through during initialization or after failure.
    gMmioReady = 1;
    gStandbyWaitNeeded = 0;
    gInitState = kDispInitInitializing;
    CHECK(!sheng_display_standby_wait_awake());
    gInitState = kDispInitFailed;
    CHECK(!sheng_display_standby_wait_awake());
    gMmioReady = 0;
    gStandbyWaitNeeded = 1;
    for (unsigned stage = kDispInitInitializing; stage <= kDispInitReady; ++stage) {
        gInitState = stage;
        CHECK(!standbyWaitAwakeSlow() && !sheng_display_standby_wait_awake());
        CHECK(gStandbyWaitNeeded && !gMmioReady);
    }
    StandbyState st{};
    IOLock lock = 0;
    st.lock = &lock;
    st.vblankLock = &irqLock;
    st.savedCbcrMask = 1;
    st.active = st.workerStarted = true;
    st.mode = SHENG_DISP_MODE_CLKGATE;
    st.state = SHENG_DISP_STATE_ASLEEP;
    st.panelQuiesced = st.clocksGated = 1;
    gState = &st;
    cold = failCold = suspended = true;
    attempt_wake(&st);
    attempt_wake(&st);
    CHECK(st.state == SHENG_DISP_STATE_ASLEEP && !isScanoutActive(&st) && suspended);
    attempt_wake(&st);
    CHECK(st.state == SHENG_DISP_STATE_FAULTED && timing[0] && timing[1] && cold);
    CHECK(sheng_display_standby_mmio_ready() && sheng_display_standby_wait_awake());
    CHECK(sheng_display_standby_control(1, SHENG_DISP_MODE_CLKGATE) == 0);
    check_blocked(&st);
    stuck = 2;
    attempt_wake(&st);
    CHECK(initCalls == 6 && timing[1] && isScanoutActive(&st) && suspended);
    check_blocked(&st);
    stuck = 0;
    attempt_wake(&st);
    CHECK(initCalls == 8 && !timing[0] && !timing[1] && !isScanoutActive(&st));
    CHECK(st.state == SHENG_DISP_STATE_ASLEEP && isPanelQuiesced(&st));
    failCold = false;
    attempt_wake(&st);
    CHECK(!suspended && st.state == SHENG_DISP_STATE_AWAKE && sheng_display_standby_mmio_ready());

    // Early DISPLAY_ON timeout and late INTF stall each require both rollback commands.
    for (unsigned late = 0; late < 2; ++late) {
        for (unsigned cmd = 0; cmd < 2; ++cmd) {
            st.state = SHENG_DISP_STATE_ASLEEP;
            timing[0] = timing[1] = st.scanoutActive = 0;
            st.panelQuiesced = 1;
            st.mode = SHENG_DISP_MODE_SOFT;
            suspended = true;
            stallStart = late;
            failDcs = (late ? 0u : 1u << 9) | (cmd ? 1u << 8 : 1u);
            attempt_wake(&st);
            CHECK(!st.panelQuiesced && !st.scanoutActive && suspended);
            check_blocked(&st);
            stallStart = false;
            failDcs = 0;
            attempt_wake(&st);
            CHECK(!suspended && st.state == SHENG_DISP_STATE_AWAKE);
            CHECK(sheng_display_standby_wait_awake() && sheng_display_standby_mmio_ready());
        }
    }
    st.state = SHENG_DISP_STATE_FAULTED;
    CHECK(sheng_display_standby_control(1, SHENG_DISP_MODE_OFF) == 0);
    CHECK(st.state == SHENG_DISP_STATE_AWAKE && !gStandbyWaitNeeded);

    // A stalled restart leaves one INTF running. Change the target to off
    // while the worker retries and exercise both power paths independently.
    st.mode = SHENG_DISP_MODE_CLKGATE;
    st.state = SHENG_DISP_STATE_ASLEEP;
    timing[0] = timing[1] = st.scanoutActive = 0;
    st.panelQuiesced = 1;
    stallStart = suspended = true;
    stuck = 1;
    attempt_wake(&st);
    CHECK(timing[0] && !timing[1] && st.scanoutActive);
    sheng_display_standby_notify(true);
    auto d = sheng_disp_standby_plan(st.mode, st.state, st.wantOff, 0, st.audit.consec_timeouts);
    CHECK(d.action == SHENG_DISP_ACTION_ENTER_CLKGATE);
    sheng_display_standby_sleep_quiesce();
    CHECK(!executeEnterStandby(&st, true, true, true) && st.scanoutActive && !biasCuts && !clockGates);
    st.state = SHENG_DISP_STATE_ASLEEP;
    st.panelQuiesced = 1;
    sheng_display_standby_sleep_quiesce();
    CHECK(!biasCuts && !clockGates);
    stuck = 0;
    failDcs = 1u << 8;
    CHECK(!executeEnterStandby(&st, true, true, true) && !st.scanoutActive && !st.panelQuiesced);
    sheng_display_standby_sleep_quiesce();
    CHECK(!biasCuts && !clockGates);
    failDcs = 0;
    CHECK(executeEnterStandby(&st, true, true, true));
    CHECK(biasCuts == 1 && clockGates == 1 && st.clocksGated);

    // Coherent wake snapshot transition tests (worker startup, wake, recovery, renewed sleep, fault, system sleep).
    {
        NativeAdrenoDisplayWakeInfo wi{};
        st.inSystemSleep = false;
        sheng_system_sleeping = 0u;
        st.wantOff = false;
        st.clocksGated = 0u;
        st.workerStarted = false;
        st.state = SHENG_DISP_STATE_AWAKE;
        now = 1000u;
        syncMmioReadyLocked(&st, true);
        CHECK(native_adreno_display_wake_info(&wi) && wi.state == SHENG_DISP_WAKE_NONE);

        st.workerStarted = true;
        st.state = SHENG_DISP_STATE_ASLEEP;
        now = 1100u;
        syncMmioReadyLocked(&st, false);
        CHECK(native_adreno_display_wake_info(&wi) && wi.state == SHENG_DISP_WAKE_ACTIVE);
        const uint32_t wakeGen = wi.gen;
        CHECK(wakeGen != 0u && wi.done_abs == 0u);

        // Repeated ACTIVE must not bump gen.
        st.state = SHENG_DISP_STATE_WAKING;
        now = 1200u;
        syncMmioReadyLocked(&st, false);
        CHECK(native_adreno_display_wake_info(&wi) && wi.state == SHENG_DISP_WAKE_ACTIVE && wi.gen == wakeGen);

        // Transition ACTIVE -> READY stamps done_abs without bumping gen again.
        st.state = SHENG_DISP_STATE_AWAKE;
        now = 1331u;
        syncMmioReadyLocked(&st, true);
        CHECK(native_adreno_display_wake_info(&wi) && wi.state == SHENG_DISP_WAKE_READY &&
              wi.gen == wakeGen && wi.done_abs == 1331u);

        // Repeated READY keeps original done_abs.
        now = 1500u;
        syncMmioReadyLocked(&st, true);
        CHECK(native_adreno_display_wake_info(&wi) && wi.done_abs == 1331u && wi.gen == wakeGen);

        // Renewed display-off cancels immediately.
        sheng_display_standby_notify(true);
        CHECK(native_adreno_display_wake_info(&wi) && wi.state == SHENG_DISP_WAKE_CANCEL && wi.done_abs == 0u);

        // Fault cancels; direct CANCEL -> READY bumps gen and stamps done_abs.
        st.wantOff = false;
        st.state = SHENG_DISP_STATE_FAULTED;
        syncMmioReadyLocked(&st, false);
        CHECK(native_adreno_display_wake_info(&wi) && wi.state == SHENG_DISP_WAKE_CANCEL);
        st.state = SHENG_DISP_STATE_AWAKE;
        now = 2000u;
        syncMmioReadyLocked(&st, true);
        CHECK(native_adreno_display_wake_info(&wi) && wi.state == SHENG_DISP_WAKE_READY &&
              wi.gen == wakeGen + 1u && wi.done_abs == 2000u);

        // Recovery pending reports ACTIVE with new gen.
        st.state = SHENG_DISP_STATE_RECOVERY_PENDING;
        now = 2100u;
        syncMmioReadyLocked(&st, false);
        CHECK(native_adreno_display_wake_info(&wi) && wi.state == SHENG_DISP_WAKE_ACTIVE && wi.gen == wakeGen + 2u);

        // Global sheng_system_sleeping overrides snapshot to CANCEL immediately.
        sheng_system_sleeping = 1u;
        CHECK(native_adreno_display_wake_info(&wi) && wi.state == SHENG_DISP_WAKE_CANCEL && wi.done_abs == 0u);
        sheng_system_sleeping = 0u;
        // Odd seqlock reports transient CONTENDED with return false (never authoritative NONE).
        const uint32_t savedSeq = gWakeSeq;
        gWakeSeq = savedSeq + 1u;
        CHECK(!native_adreno_display_wake_info(&wi) && wi.state == SHENG_DISP_WAKE_CONTENDED);
        gWakeSeq = savedSeq;
        st.state = SHENG_DISP_STATE_AWAKE;
        st.wantOff = false;
        syncMmioReadyLocked(&st, true);
    }
    gState = nullptr;
}
#endif

int main(void)
{
    test_ktz8866_bl_en();
    test_dsi_6g_offsets_and_dcs_packing();
    test_disp_cc_order_and_clock_guard();
    test_standby_fsm_and_formatter();
    test_vblank_constants();
    test_panel_init_recovery_and_late_frame_interleavings();
    test_mmio_ready_and_ungate_failure_contract();
    test_recovery_targets();
#ifdef SHENG_TEST_STANDBY_RUNTIME
    test_runtime_recovery();
    test_vblank_irq();
    test_deferred_spi_and_dp_clock();
    test_external_irq_lifetime();
#endif
    printf("display_standby_host: %u checks PASS\n", g_checks);
    return 0;
}
