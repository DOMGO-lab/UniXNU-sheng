// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of the Wi-Fi link steps across platform sleep (ShengWifiSleepLink.h): levels, what a sleep reaches when a step fails, the
// configuration space saved before PERST# and written back after, PMCSR, capability lookup and the LTSSM states.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../ShengWifiSleepLink.h"

static unsigned checks;
#define CHECK(x) do {if (!(x)) {fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #x); exit(1);} ++checks;} while (0)

static void levels(void)
{
    for (int v = 0; v <= 3; ++v) CHECK(sheng_wifi_sleep_level_valid(v));
    CHECK(!sheng_wifi_sleep_level_valid(-1));
    CHECK(!sheng_wifi_sleep_level_valid(4));
    CHECK(SHENG_WIFI_SLEEP_RADIO == 1 && SHENG_WIFI_SLEEP_M3 == 2 && SHENG_WIFI_SLEEP_L2 == 3);
}

// Each step is tried only when the one before it worked; a failed step leaves the link where the previous one put it.
static void l2_fallback_levels(void)
{
    CHECK(sheng_wifi_sleep_reached(SHENG_WIFI_SLEEP_RADIO, 1, 1) == ShengWifiLinkOn);
    CHECK(sheng_wifi_sleep_reached(SHENG_WIFI_SLEEP_M3, 0, 1) == ShengWifiLinkOn);
    CHECK(sheng_wifi_sleep_reached(SHENG_WIFI_SLEEP_M3, 1, 1) == ShengWifiLinkM3);
    CHECK(sheng_wifi_sleep_reached(SHENG_WIFI_SLEEP_L2, 0, 1) == ShengWifiLinkOn);
    CHECK(sheng_wifi_sleep_reached(SHENG_WIFI_SLEEP_L2, 1, 0) == ShengWifiLinkM3);
    CHECK(sheng_wifi_sleep_reached(SHENG_WIFI_SLEEP_L2, 1, 1) == ShengWifiLinkL2);
    CHECK(sheng_wifi_sleep_reached(0, 1, 1) == ShengWifiLinkOn);
}

static int has(const uint16_t *o, unsigned n, uint16_t want)
{
    for (unsigned i = 0; i < n; ++i) if (o[i] == want) return (int)i + 1;
    return 0;
}

// pci_restore_state: the PCIe capability's controls, the header (BARs before the command), then MSI with its enable last.
static void restore_list_contents(void)
{
    uint16_t o[32];
    const unsigned n = sheng_pcie_cfg_save_list(0x70, 0x50, 1, o, 32);
    CHECK(n == 17);
    const uint16_t want[] = {0x78, 0x80, 0x98, 0xa0, 0x3c, 0x24, 0x20, 0x1c, 0x18, 0x14, 0x10, 0x0c, 0x54, 0x58, 0x5c, 0x50, 0x04};
    CHECK(memcmp(o, want, sizeof want) == 0);
    CHECK(has(o, n, 0x10) < has(o, n, 0x04));      // BAR0 before the command
    CHECK(has(o, n, 0x5c) < has(o, n, 0x50));      // MSI data before its enable
    CHECK(o[n - 1] == 0x04);                       // memory decode and bus master last
    const unsigned m = sheng_pcie_cfg_save_list(0x70, 0x50, 0, o, 32);
    CHECK(m == 16);
    CHECK(has(o, m, 0x58) && !has(o, m, 0x5c));     // 32-bit MSI: data at +8
    CHECK(sheng_pcie_cfg_save_list(0x70, 0x50, 1, o, 16) == 0);
    CHECK(sheng_pcie_cfg_save_list(0, 0x50, 1, o, 32) == 0);
    CHECK(sheng_pcie_cfg_save_list(0x70, 0, 1, o, 32) == 0);
    CHECK(SHENG_PCIE_CFG_SAVE_MAX >= 17);
}

static void pmcsr_d3_d0(void)
{
    CHECK(sheng_pcie_pmcsr_word(0x00000008u, 1) == 0x0000000bu);
    CHECK(sheng_pcie_pmcsr_word(0x0000000bu, 0) == 0x00000008u);
    CHECK(sheng_pcie_pmcsr_word(0xabcd0001u, 1) == 0xabcd0003u);
    CHECK(sheng_pcie_pmcsr_word(0x00000003u, 0) == 0u);
}

static void find_capability(void)
{
    uint32_t cfg[64] = {0};
    cfg[0x34 / 4] = 0x40;
    cfg[0x40 / 4] = 0x01u | 0x50u << 8;          // PM, next 0x50
    cfg[0x50 / 4] = 0x05u | 0x70u << 8;          // MSI, next 0x70
    cfg[0x70 / 4] = 0x10u;                       // PCIe, end
    CHECK(sheng_pcie_find_cap(cfg, 0x01) == 0x40);
    CHECK(sheng_pcie_find_cap(cfg, 0x05) == 0x50);
    CHECK(sheng_pcie_find_cap(cfg, 0x10) == 0x70);
    CHECK(sheng_pcie_find_cap(cfg, 0x11) == 0);
    cfg[0x70 / 4] = 0x10u | 0x70u << 8;          // a loop ends
    CHECK(sheng_pcie_find_cap(cfg, 0x11) == 0);
    cfg[0x34 / 4] = 0x3c;                        // a pointer into the header is not a capability
    CHECK(sheng_pcie_find_cap(cfg, 0x01) == 0);
}

// pcie-designware.h DW_PCIE_LTSSM_L0 0x11, DW_PCIE_LTSSM_L2_IDLE 0x15; the port debug registers WifiProbe already reads.
static void ltssm_states(void)
{
    CHECK(sheng_pcie_ltssm_l2(0x15u));
    CHECK(sheng_pcie_ltssm_l2(0xabcd0015u));
    CHECK(!sheng_pcie_ltssm_l2(0x11u));
    CHECK(sheng_pcie_link_up(0x11u, 1u << 4));
    CHECK(!sheng_pcie_link_up(0x11u, 0));
    CHECK(!sheng_pcie_link_up(0x15u, 1u << 4));
    CHECK(SHENG_PCIE_ELBI_SYS_CTRL == 0xf24u && SHENG_PCIE_ELBI_PME_TURNOFF == 1u << 4);
    CHECK(SHENG_PCIE_PARF_LTSSM_EN == 1u << 8 && SHENG_PCIE_PERST_GPIO == 94u);
}

static void l2_reinit_helpers(void)
{
    // CRC-8 (poly 7, MSB first) of 16-bit BDF for SM8550 PARF SID hash table (qcom_pcie_config_sid_1_9_0):
    // requester 0 -> 0x00; requester 0x0001 -> 0x07; requester 0x0100 (bus 1 dev 0) -> 0x15.
    CHECK(sheng_pcie_sid_crc8(0x0000u) == 0x00u);
    CHECK(sheng_pcie_sid_crc8(0x0001u) == 0x07u);
    CHECK(sheng_pcie_sid_crc8(0x0100u) == 0x15u);
    // PCI Type 1 header memory base/limit register (+0x20): [15:4] = base[31:20], [31:20] = limit[31:20].
    CHECK(sheng_pcie_mem_window_word(0x60200000u, 0x00e00000u) == 0x60f06020u);
    CHECK(SHENG_PCIE_PARF_MAP_SIZE >= 0x3000u);
    CHECK(SHENG_PCIE_T_PVPERL_MS >= 100u);
    // Clearing Bus Master (bit 2) and Memory Space (bit 1) before D3hot preserves status/other command bits.
    CHECK(sheng_pcie_cmd_disable_word(0x00100007u) == 0x00100001u);
    CHECK(sheng_pcie_cmd_disable_word(0x00100006u) == 0x00100000u);
}

int main(void)
{
    levels();
    l2_fallback_levels();
    restore_list_contents();
    pmcsr_d3_d0();
    find_capability();
    ltssm_states();
    l2_reinit_helpers();
    printf("wifi sleep link host: %u checks PASS\n", checks);
    return 0;
}
