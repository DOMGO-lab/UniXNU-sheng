// SPDX-License-Identifier: BSD-2-Clause-Patent
// The WCN7850's link across platform sleep (HANDOFF TODO-3.2; kern.unixnu_wifi_sleep_off, default 0), the steps WifiNet.cpp and
// WifiProbe.cpp take in order, each only when the one before it worked:
// 1 (SHENG_WIFI_SLEEP_RADIO): the radio off and back on (dc47b06).
// 2 (SHENG_WIFI_SLEEP_M3): then the firmware is told the host suspends (WMI WoW enable, HTC suspend complete, as ath12k wow.c) and MHI
//   goes to M3 (ath12k_hif_suspend), on the wireless worker; after the wake M3 -> M0 and the WoW wakeup indication. No firmware reload.
// 3 (SHENG_WIFI_SLEEP_L2): then the worker is parked, the endpoint saved and put in D3hot, the root port sends PME_Turn_Off (ELBI
//   SYS_CTRL bit 4, pcie-qcom.c), the link goes to L2 and PERST# is held low; after the wake PERST# high, the LTSSM retrains, the
//   configuration space is written back (pci_restore_state's order), D0, and the worker runs again.
// Values: pcie-qcom.c (ELBI_SYS_CTRL_PME_TURNOFF_MSG, LTSSM_EN), pcie-designware.h (LTSSM L0 0x11, L2_IDLE 0x15), sm8550.dtsi (elbi at
// 0x60000f20: the DBI page WifiProbe maps, offset 0xf20), WifiProbe.cpp (PERST# GPIO 94). Pure C, host-tested by
// tests/wifi_sleep_link_host.c.
#ifndef SHENG_WIFI_SLEEP_LINK_H
#define SHENG_WIFI_SLEEP_LINK_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define SHENG_WIFI_SLEEP_RADIO 1
#define SHENG_WIFI_SLEEP_M3 2
#define SHENG_WIFI_SLEEP_L2 3

static inline int sheng_wifi_sleep_level_valid(int value) {return value >= 0 && value <= SHENG_WIFI_SLEEP_L2;}

enum {ShengWifiLinkOn = 0, ShengWifiLinkM3 = 1, ShengWifiLinkL2 = 2};

// Where the link is during the sleep, from the level asked and whether M3 and L2 worked.
static inline int sheng_wifi_sleep_reached(int level, int m3_ok, int l2_ok)
{
    if (level < SHENG_WIFI_SLEEP_M3 || !m3_ok) return ShengWifiLinkOn;
    if (level < SHENG_WIFI_SLEEP_L2 || !l2_ok) return ShengWifiLinkM3;
    return ShengWifiLinkL2;
}

// ---- configuration space across PERST# ----
#define SHENG_PCIE_CFG_SAVE_MAX 20u

// The dwords to save before PERST# and to write back once the link is up, in the order they are written back (pci_restore_state): the
// PCIe capability's controls (device, link, device 2, link 2), the header from the interrupt line down through the BARs (the command
// last of all, so that memory decoding and bus mastering come on with the BARs right), MSI with its control (enable) after its address
// and data. Returns the count, 0 when a capability is missing or capacity is short.
static inline unsigned sheng_pcie_cfg_save_list(uint8_t pcie_cap, uint8_t msi_cap, int msi64, uint16_t *o, unsigned capacity)
{
    const unsigned need = 4u + 1u + 6u + 1u + (msi64 ? 4u : 3u) + 1u;
    if (!pcie_cap || !msi_cap || capacity < need) return 0;
    unsigned n = 0;
    o[n++] = (uint16_t)(pcie_cap + 0x08u);
    o[n++] = (uint16_t)(pcie_cap + 0x10u);
    o[n++] = (uint16_t)(pcie_cap + 0x28u);
    o[n++] = (uint16_t)(pcie_cap + 0x30u);
    o[n++] = 0x3c;
    for (uint16_t bar = 0x24; bar >= 0x10; bar = (uint16_t)(bar - 4u)) o[n++] = bar;
    o[n++] = 0x0c;
    o[n++] = (uint16_t)(msi_cap + 0x04u);
    if (msi64) o[n++] = (uint16_t)(msi_cap + 0x08u);
    o[n++] = (uint16_t)(msi_cap + (msi64 ? 0x0cu : 0x08u));
    o[n++] = msi_cap;
    o[n++] = 0x04;
    return n;
}

// The PM capability's PMCSR dword (at +4) with the power state D3hot or D0 (pci_raw_set_power_state: the other bits as read).
static inline uint32_t sheng_pcie_pmcsr_word(uint32_t pmcsr, int d3) {return (pmcsr & ~3u) | (d3 ? 3u : 0u);}

// A capability's offset from a copy of the first 256 bytes of configuration space, 0 when there is none.
static inline uint8_t sheng_pcie_find_cap(const uint32_t cfg[64], uint8_t id)
{
    uint8_t cap = (uint8_t)(cfg[0x34 / 4] & 0xfcu);
    for (unsigned guard = 0; cap >= 0x40 && guard < 48; ++guard) {
        const uint32_t w = cfg[cap / 4];
        if ((uint8_t)w == id) return cap;
        cap = (uint8_t)((w >> 8) & 0xfcu);
    }
    return 0;
}

// ---- the root port ----
#define SHENG_PCIE_ELBI_SYS_CTRL 0xf24u           // DBI page offset: elbi 0x60000f20 + ELBI_SYS_CTRL 0x04
#define SHENG_PCIE_ELBI_PME_TURNOFF (1u << 4)     // ELBI_SYS_CTRL_PME_TURNOFF_MSG
#define SHENG_PCIE_PARF_LTSSM_EN (1u << 8)        // PARF_LTSSM LTSSM_EN
#define SHENG_PCIE_PARF_MAP_SIZE 0x3000u          // covers PARF_DEVICE_TYPE (0x1000) and SID hash table (0x2000..0x2c00)
#define SHENG_PCIE_PERST_GPIO 94u
#define SHENG_PCIE_LTSSM_L0 0x11u
#define SHENG_PCIE_LTSSM_L2_IDLE 0x15u
#define SHENG_PCIE_L2_WAIT_MS 10u                 // PCIE_PME_TO_L2_TIMEOUT_US: a missing PME_TO_Ack is not fatal
#define SHENG_PCIE_T_PVPERL_MS 100u               // PCIe r6.0 T_PVPERL: PERST# low with stable REFCLK/PHY before deassert

// Clear Memory Space (bit 1) and Bus Master (bit 2) in PCI Command register (+0x04) before D3hot (cnss_pci_suspend_bus).
static inline uint32_t sheng_pcie_cmd_disable_word(uint32_t cmd) {return cmd & ~6u;}

static inline int sheng_pcie_ltssm_l2(uint32_t port_debug0) {return (port_debug0 & 0x3fu) == SHENG_PCIE_LTSSM_L2_IDLE;}
// WifiProbe's link-up test: port debug 1 bit 4 (link up) and the LTSSM in L0.
static inline int sheng_pcie_link_up(uint32_t port_debug0, uint32_t port_debug1)
{
    return (port_debug1 & (1u << 4)) && (port_debug0 & 0x3fu) == SHENG_PCIE_LTSSM_L0;
}

// qcom_pcie_config_sid_1_9_0: CRC-8 (polynomial 7, MSB first) of a 16-bit PCIe requester BDF, high byte first.
static inline uint8_t sheng_pcie_sid_crc8(uint16_t bdf)
{
    uint8_t crc = 0;
    const uint8_t bytes[2] = {(uint8_t)(bdf >> 8), (uint8_t)bdf};
    for (unsigned i = 0; i < 2; ++i) {
        crc ^= bytes[i];
        for (int bit = 0; bit < 8; ++bit) crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 7u) : (uint8_t)(crc << 1);
    }
    return crc;
}

// PCI Type 1 bridge memory base/limit register (+0x20): [15:4] = base[31:20], [31:20] = limit[31:20].
static inline uint32_t sheng_pcie_mem_window_word(uint64_t base, uint64_t size)
{
    return (uint32_t)(((base + size - 1u) & 0xfff00000u) | ((base >> 16) & 0xfff0u));
}

#ifdef __cplusplus
}
#endif
#endif
