// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of system-level platform sleep: the RPMh sleep and wake sets (QcomRpmh.c) and their plan, and the PDC wake pin words
// (ShengSleepSystem.h).
#include <stdio.h>
#include <stdlib.h>
#include "../ShengSleepSystem.h"

static unsigned checks;
#define CHECK(x) do {if (!(x)) {fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #x); exit(1);} ++checks;} while (0)

static const QcomRpmhWrite *find(const QcomRpmhWrite *w, unsigned n, uint32_t offset)
{
    const QcomRpmhWrite *hit = NULL;
    for (unsigned i = 0; i < n; ++i) if (w[i].offset == offset) hit = &w[i];
    return hit;
}

// rpmh.c: sleep sets ask for no response, wake sets for one; rpmh-rsc.c __tcs_buffer_write: msgid, addr, data per command, then the
// command enables; no control write and no trigger (the RSC sends the set itself).
static void set_request_sleep(const QcomRscLayout *l)
{
    const uint32_t a[2] = {0x30010, 0x50000}, v[2] = {0, 1u << 30};
    QcomRpmhWrite w[16];
    const unsigned n = qcom_rpmh_set_request(l, 3, a, v, 2, 0, w, 16);
    CHECK(n == 7);
    const uint32_t base = l->tcs_stride * 3;
    CHECK(find(w, n, base + l->cmd_msgid)->value == 0x10008u);
    CHECK(find(w, n, base + l->cmd_addr)->value == 0x30010u);
    CHECK(find(w, n, base + l->cmd_data)->value == 0u);
    CHECK(find(w, n, base + l->cmd_stride + l->cmd_msgid)->value == 0x10008u);
    CHECK(find(w, n, base + l->cmd_stride + l->cmd_data)->value == 1u << 30);
    CHECK(find(w, n, base + l->cmd_enable)->value == 3u);
    CHECK(w[n - 1].offset == base + l->cmd_enable);
    CHECK(find(w, n, base + l->control) == NULL);
    CHECK(find(w, n, l->irq_clear) == NULL);
}

static void set_request_wake(const QcomRscLayout *l)
{
    const uint32_t a[1] = {0x30010}, v[1] = {3};
    QcomRpmhWrite w[16];
    const unsigned n = qcom_rpmh_set_request(l, 5, a, v, 1, 1, w, 16);
    CHECK(n == 4);
    CHECK(find(w, n, l->tcs_stride * 5 + l->cmd_msgid)->value == 0x10108u);
    CHECK(find(w, n, l->tcs_stride * 5 + l->cmd_data)->value == 3u);
    CHECK(qcom_rpmh_set_request(l, 5, a, v, 0, 1, w, 16) == 0);
    CHECK(qcom_rpmh_set_request(l, 5, a, v, 5, 1, w, 16) == 0);
    CHECK(qcom_rpmh_set_request(l, 5, a, v, 1, 1, w, 3) == 0);
}

static void invalidate_clears_enable(const QcomRscLayout *l)
{
    QcomRpmhWrite w[2];
    CHECK(qcom_rpmh_invalidate(l, 4, w, 2) == 1);
    CHECK(w[0].offset == l->tcs_stride * 4 + l->cmd_enable && w[0].value == 0);
    CHECK(qcom_rpmh_invalidate(l, 4, w, 0) == 0);
}

// bcm-voter.c tcs_list_gen: the last BCM of each VCD run commits; tcs_cmd_gen: a zero vote is not valid.
static void bcm_commit_last_of_vcd(void)
{
    const ShengRpmhVote v[5] = {
        {0x50000, 10, 10, 1, 0}, {0x50004, 20, 20, 1, 0}, {0x50008, 0, 8, 1, 1}, {0x30000, 2, 0, 0, 0}, {0x5000c, 0, 1, 1, 3}};
    CHECK(!sheng_rpmh_bcm_commit(v, 5, 0));
    CHECK(sheng_rpmh_bcm_commit(v, 5, 1));
    CHECK(sheng_rpmh_bcm_commit(v, 5, 2));
    CHECK(!sheng_rpmh_bcm_commit(v, 5, 3));   // an ARC has no commit bit
    CHECK(sheng_rpmh_bcm_commit(v, 5, 4));
    CHECK(sheng_rpmh_vote_data(&v[0], 1, 0) == ((1u << 29) | (10u << 14) | 10u));
    CHECK(sheng_rpmh_vote_data(&v[0], 0, 0) == 0u);
    CHECK(sheng_rpmh_vote_data(&v[1], 0, 1) == (1u << 30));
    CHECK(sheng_rpmh_vote_data(&v[2], 1, 1) == ((1u << 30) | (1u << 29) | 8u));
    CHECK(sheng_rpmh_vote_data(&v[3], 1, 0) == 2u);
    CHECK(sheng_rpmh_vote_data(&v[3], 0, 0) == 0u);
    const ShengRpmhVote big = {0x50010, 0x5000, 0x4000, 1, 2};
    CHECK(sheng_rpmh_vote_data(&big, 1, 1) == ((1u << 30) | (1u << 29) | (0x3fffu << 14) | 0x3fffu));
}

// Every address of the sleep set is in the wake set too, with the vote it had awake, and in the same order.
static void sleep_wake_pairs_match(const QcomRscLayout *l)
{
    const ShengRpmhVote v[3] = {{0x50000, 10, 10, 1, 0}, {0x30000, 3, 0, 0, 0}, {0x30010, 1, 0, 0, 0}};
    QcomRpmhWrite w[64];
    const unsigned n = sheng_sleep_rpmh_plan(l, v, 3, w, 64);
    CHECK(n != 0);
    for (unsigned c = 0; c < 3; ++c) {
        const uint32_t s = l->tcs_stride * SHENG_RSC_SLEEP_TCS + l->cmd_stride * c, k = l->tcs_stride * SHENG_RSC_WAKE_TCS + l->cmd_stride * c;
        CHECK(find(w, n, s + l->cmd_addr)->value == v[c].address);
        CHECK(find(w, n, k + l->cmd_addr)->value == v[c].address);
        CHECK(find(w, n, s + l->cmd_data)->value == sheng_rpmh_vote_data(&v[c], 0, sheng_rpmh_bcm_commit(v, 3, c)));
        CHECK(find(w, n, k + l->cmd_data)->value == sheng_rpmh_vote_data(&v[c], 1, sheng_rpmh_bcm_commit(v, 3, c)));
        CHECK(find(w, n, s + l->cmd_msgid)->value == 0x10008u);
        CHECK(find(w, n, k + l->cmd_msgid)->value == 0x10108u);
    }
    CHECK(find(w, n, l->tcs_stride * SHENG_RSC_SLEEP_TCS + l->cmd_enable)->value == 7u);
    CHECK(find(w, n, l->tcs_stride * SHENG_RSC_WAKE_TCS + l->cmd_enable)->value == 7u);
    // the second TCS of each set is emptied, so that no stale set is left there
    CHECK(find(w, n, l->tcs_stride * (SHENG_RSC_SLEEP_TCS + 1) + l->cmd_enable)->value == 0u);
    CHECK(find(w, n, l->tcs_stride * (SHENG_RSC_WAKE_TCS + 1) + l->cmd_enable)->value == 0u);
    // no active TCS is written
    for (unsigned i = 0; i < n; ++i) CHECK(w[i].offset >= l->tcs_stride * SHENG_RSC_SLEEP_TCS);
}

static void plan_splits_tcs(const QcomRscLayout *l)
{
    const ShengRpmhVote v[5] = {
        {0x30000, 3, 0, 0, 0}, {0x30010, 1, 0, 0, 0}, {0x30020, 2, 0, 0, 0}, {0x30030, 4, 0, 0, 0}, {0x30040, 5, 0, 0, 0}};
    QcomRpmhWrite w[64];
    const unsigned n = sheng_sleep_rpmh_plan(l, v, 5, w, 64);
    CHECK(n != 0);
    CHECK(find(w, n, l->tcs_stride * 3 + l->cmd_enable)->value == 0xfu);
    CHECK(find(w, n, l->tcs_stride * 4 + l->cmd_enable)->value == 1u);
    CHECK(find(w, n, l->tcs_stride * 4 + l->cmd_addr)->value == 0x30040u);
    CHECK(find(w, n, l->tcs_stride * 5 + l->cmd_enable)->value == 0xfu);
    CHECK(find(w, n, l->tcs_stride * 6 + l->cmd_enable)->value == 1u);
    CHECK(find(w, n, l->tcs_stride * 6 + l->cmd_data)->value == 5u);
}

static void plan_rejects(const QcomRscLayout *l)
{
    ShengRpmhVote v[9];
    for (unsigned i = 0; i < 9; ++i) v[i] = (ShengRpmhVote){0x30000 + 16 * i, 1, 0, 0, 0};
    QcomRpmhWrite w[96];
    CHECK(sheng_sleep_rpmh_plan(l, v, 9, w, 96) == 0);
    CHECK(sheng_sleep_rpmh_plan(l, v, 0, w, 96) == 0);
    CHECK(sheng_sleep_rpmh_plan(l, v, 8, w, 96) != 0);
    CHECK(sheng_sleep_rpmh_plan(l, v, 8, w, 10) == 0);
    // a VCD run cut by the end of a TCS would lose its commit there
    ShengRpmhVote s[5] = {{0x30000, 1, 0, 0, 0}, {0x30010, 1, 0, 0, 0}, {0x30020, 1, 0, 0, 0}, {0x50000, 1, 1, 1, 2}, {0x50004, 1, 1, 1, 2}};
    CHECK(sheng_sleep_rpmh_plan(l, s, 5, w, 96) == 0);
    s[4].vcd = 3;
    CHECK(sheng_sleep_rpmh_plan(l, s, 5, w, 96) != 0);
}

static void clear_all_sets(const QcomRscLayout *l)
{
    QcomRpmhWrite w[8];
    const unsigned n = sheng_sleep_rpmh_clear(l, w, 8);
    CHECK(n == 4);
    for (unsigned t = 3; t <= 6; ++t) CHECK(find(w, n, l->tcs_stride * t + l->cmd_enable)->value == 0u);
    CHECK(sheng_sleep_rpmh_clear(l, w, 3) == 0);
}

// qcom-pdc.c: before 3.2 the enables are a bank of bits, from 3.2 bit 3 of each pin's IRQ_i_CFG; the type stays in bits 2:0.
static void pdc_words(void)
{
    CHECK(sheng_pdc_v32(0x00030200u));
    CHECK(sheng_pdc_v32(0x00040000u));
    CHECK(!sheng_pdc_v32(0x00030100u));
    CHECK(!sheng_pdc_v32(0x000201ffu));
    CHECK(sheng_pdc_cfg_word(0xfffffff0u, SHENG_PDC_LEVEL_HIGH, 1, 1) == 0xfffffffcu);
    CHECK(sheng_pdc_cfg_word(0x00000008u, SHENG_PDC_LEVEL_HIGH, 0, 1) == 0x00000004u);
    CHECK(sheng_pdc_cfg_word(0x00000008u, SHENG_PDC_LEVEL_HIGH, 0, 0) == 0x0000000cu);   // before 3.2 bit 3 is not the enable
    CHECK(sheng_pdc_cfg_word(0x00000003u, SHENG_PDC_LEVEL_HIGH, 1, 0) == 0x00000004u);
    CHECK(sheng_pdc_bank_offset(SHENG_PDC_LID_PIN) == 0x10u + 4u * 3u);
    CHECK(sheng_pdc_bank_word(0u, SHENG_PDC_LID_PIN, 1) == 1u << 24);
    CHECK(sheng_pdc_bank_word(0xffffffffu, SHENG_PDC_LID_PIN, 0) == ~(1u << 24));
    CHECK(sheng_pdc_cfg_offset(SHENG_PDC_LID_PIN) == 0x110u + 4u * 120u);
}

// sm8550.dtsi qcom,pdc-ranges and pinctrl-sm8550.c sm8550_pdc_map {171, 120}.
static void pdc_spi_mapping(void)
{
    CHECK(sheng_pdc_spi(SHENG_PDC_LID_PIN) == 635u);
    CHECK(SHENG_PDC_LID_INTID == 32u + 635u);
    CHECK(sheng_pdc_spi(SHENG_PDC_POWER_PIN) == 481u);
    CHECK(sheng_pdc_spi(0) == 480u);
    CHECK(sheng_pdc_spi(93) == 573u);
    CHECK(sheng_pdc_spi(94) == 609u);
    CHECK(sheng_pdc_spi(125) == 63u);
    CHECK(sheng_pdc_spi(137) == 727u);
    CHECK(sheng_pdc_spi(142) == 255u);
    CHECK(sheng_pdc_spi(143) == SHENG_PDC_NO_SPI);
}

// The lid pin is level high (open) while armed: armed only when the lid was closed as the sleep began, else it would wake at once.
static void pdc_lid_only_when_closed(void)
{
    CHECK(sheng_pdc_lid_arm(SHENG_SLEEP_SYS_PDC_LID, 1));
    CHECK(!sheng_pdc_lid_arm(SHENG_SLEEP_SYS_PDC_LID, 0));
    CHECK(!sheng_pdc_lid_arm(SHENG_SLEEP_SYS_RPMH, 1));
    CHECK(!sheng_pdc_lid_arm(0, 1));
}

// The lid's PDC line is off while awake (it stormed at 184,000 interrupts a second on cd88cg); it comes on only for a sleep with bit 2
// once it is attached.
static void lid_line_window(void)
{
    CHECK(sheng_pdc_lid_window(SHENG_SLEEP_SYS_PDC_LID, 1));
    CHECK(sheng_pdc_lid_window(SHENG_SLEEP_SYS_ALL, 1));
    CHECK(!sheng_pdc_lid_window(SHENG_SLEEP_SYS_PDC_LID, 0));
    CHECK(!sheng_pdc_lid_window(SHENG_SLEEP_SYS_RPMH, 1));
    CHECK(!sheng_pdc_lid_window(0, 1));
}

static void control_values(void)
{
    CHECK(SHENG_SLEEP_SYS_ALL == 31u);
    CHECK(sheng_sleep_system_valid(0));
    CHECK(sheng_sleep_system_valid(SHENG_SLEEP_SYS_ALL));
    CHECK(!sheng_sleep_system_valid(32));
    CHECK(!sheng_sleep_system_valid(-1));
    // xo, mmcx, and mm1 only mean something inside the RPMh sets
    CHECK(!sheng_sleep_system_valid(SHENG_SLEEP_SYS_XO));
    CHECK(!sheng_sleep_system_valid(SHENG_SLEEP_SYS_MMCX));
    CHECK(!sheng_sleep_system_valid(SHENG_SLEEP_SYS_MM1));
    CHECK(!sheng_sleep_system_valid(SHENG_SLEEP_SYS_XO | SHENG_SLEEP_SYS_MMCX));
    CHECK(!sheng_sleep_system_valid(SHENG_SLEEP_SYS_MMCX | SHENG_SLEEP_SYS_MM1));
    CHECK(sheng_sleep_system_valid(SHENG_SLEEP_SYS_XO | SHENG_SLEEP_SYS_RPMH));
    CHECK(sheng_sleep_system_valid(SHENG_SLEEP_SYS_MMCX | SHENG_SLEEP_SYS_RPMH));
    CHECK(sheng_sleep_system_valid(SHENG_SLEEP_SYS_MM1 | SHENG_SLEEP_SYS_RPMH));
    CHECK(sheng_sleep_system_valid(SHENG_SLEEP_SYS_RPMH | SHENG_SLEEP_SYS_PDC_LID | SHENG_SLEEP_SYS_MMCX));
    CHECK(sheng_sleep_system_valid(SHENG_SLEEP_SYS_RPMH | SHENG_SLEEP_SYS_PDC_LID | SHENG_SLEEP_SYS_MM1));
    CHECK(sheng_sleep_system_valid(SHENG_SLEEP_SYS_RPMH | SHENG_SLEEP_SYS_PDC_LID | SHENG_SLEEP_SYS_MMCX | SHENG_SLEEP_SYS_MM1));
    CHECK(!sheng_sleep_system_want_mmcx(0));
    CHECK(!sheng_sleep_system_want_mmcx(SHENG_SLEEP_SYS_RPMH | SHENG_SLEEP_SYS_PDC_LID));
    CHECK(!sheng_sleep_system_want_mmcx(SHENG_SLEEP_SYS_MMCX));
    CHECK(!sheng_sleep_system_want_mmcx(SHENG_SLEEP_SYS_RPMH | SHENG_SLEEP_SYS_MM1));
    CHECK(sheng_sleep_system_want_mmcx(SHENG_SLEEP_SYS_RPMH | SHENG_SLEEP_SYS_MMCX));
    CHECK(sheng_sleep_system_want_mmcx(SHENG_SLEEP_SYS_ALL));
    CHECK(!sheng_sleep_system_want_mm1(0));
    CHECK(!sheng_sleep_system_want_mm1(SHENG_SLEEP_SYS_RPMH | SHENG_SLEEP_SYS_PDC_LID));
    CHECK(!sheng_sleep_system_want_mm1(SHENG_SLEEP_SYS_MM1));
    CHECK(!sheng_sleep_system_want_mm1(SHENG_SLEEP_SYS_RPMH | SHENG_SLEEP_SYS_MMCX));
    CHECK(sheng_sleep_system_want_mm1(SHENG_SLEEP_SYS_RPMH | SHENG_SLEEP_SYS_MM1));
    CHECK(sheng_sleep_system_want_mm1(SHENG_SLEEP_SYS_ALL));
}

// Verify realistic sheng vote layouts: 4 votes (SH0/MC0/ACV + mxc.lvl -> fits in 1 TCS), 5 votes (+ MM1 -> spills cleanly to TCS 4/6
// without cutting a VCD run because index 3 is mxc ARC), and 6 votes (+ mmcx.lvl + MM1 -> cd88cg4 baseline).
static void sheng_rail_split_plans(const QcomRscLayout *l)
{
    const ShengRpmhVote v4[4] = {
        {0x50000, 10, 10, 1, 0}, {0x50004, 20, 20, 1, 1}, {0x50008, 0, 8, 1, 2}, {0x30020, 7, 0, 0, 0}};
    const ShengRpmhVote v5[5] = {
        {0x50000, 10, 10, 1, 0}, {0x50004, 20, 20, 1, 1}, {0x50008, 0, 8, 1, 2}, {0x30020, 7, 0, 0, 0}, {0x50010, 0, 1, 1, 0xff}};
    const ShengRpmhVote v6[6] = {
        {0x50000, 10, 10, 1, 0}, {0x50004, 20, 20, 1, 1}, {0x50008, 0, 8, 1, 2},
        {0x30020, 7, 0, 0, 0}, {0x30030, 8, 0, 0, 0}, {0x50010, 0, 1, 1, 0xff}};
    QcomRpmhWrite w[96];
    const unsigned n4 = sheng_sleep_rpmh_plan(l, v4, 4, w, 96);
    CHECK(n4 != 0);
    CHECK(find(w, n4, l->tcs_stride * 3 + l->cmd_enable)->value == 0xfu);
    CHECK(find(w, n4, l->tcs_stride * 4 + l->cmd_enable)->value == 0u);
    const unsigned n5 = sheng_sleep_rpmh_plan(l, v5, 5, w, 96);
    CHECK(n5 != 0);
    CHECK(find(w, n5, l->tcs_stride * 3 + l->cmd_enable)->value == 0xfu);
    CHECK(find(w, n5, l->tcs_stride * 4 + l->cmd_enable)->value == 1u);
    CHECK(find(w, n5, l->tcs_stride * 4 + l->cmd_addr)->value == 0x50010u);
    CHECK(find(w, n5, l->tcs_stride * 6 + l->cmd_data)->value == ((1u << 30) | (1u << 29) | 1u));
    const unsigned n6 = sheng_sleep_rpmh_plan(l, v6, 6, w, 96);
    CHECK(n6 != 0);
    CHECK(find(w, n6, l->tcs_stride * 4 + l->cmd_enable)->value == 3u);
    CHECK(find(w, n6, l->tcs_stride * 6 + l->cmd_data)->value == 8u);
}

int main(void)
{
    const QcomRscLayout v2 = qcom_rsc_layout(0x00020000u), v3 = qcom_rsc_layout(0x00030000u);
    const QcomRscLayout *layouts[2] = {&v2, &v3};
    for (unsigned i = 0; i < 2; ++i) {
        set_request_sleep(layouts[i]);
        set_request_wake(layouts[i]);
        invalidate_clears_enable(layouts[i]);
        sleep_wake_pairs_match(layouts[i]);
        plan_splits_tcs(layouts[i]);
        plan_rejects(layouts[i]);
        clear_all_sets(layouts[i]);
        sheng_rail_split_plans(layouts[i]);
    }
    bcm_commit_last_of_vcd();
    pdc_words();
    pdc_spi_mapping();
    pdc_lid_only_when_closed();
    control_values();
    lid_line_window();
    printf("sheng sleep system host: %u checks PASS\n", checks);
    return 0;
}
