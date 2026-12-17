/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * TSN Lab T1S MAC-PHY (OASPI + t1s_mac + 10BASE-T1S PHY) - the part of the
 * LAN865x driver that differs for this device.  Everything else (TC6 SPI
 * protocol, data path, IRQ, PHY over MMS 2..4, PLCA standard registers,
 * health / recovery, /dev/lan865xN) is the shared LAN865x code.
 *
 * Selected by DT compatible "tsnlab,t1s-oaspi" (LAN865X_CHIP_T1S).
 */
#ifndef T1S_OASPI_H
#define T1S_OASPI_H

#include <linux/types.h>

struct lan865x_priv;
struct oa_tc6;
struct spi_device;

/* priv->chip */
#define LAN865X_CHIP_LAN865X 0
#define LAN865X_CHIP_T1S 1

#define T1S_IS(priv) ((priv)->chip == LAN865X_CHIP_T1S)

/* MMS1 = t1s_mac register file (mac/rtl/t1s_mac_regs.v), 32-bit word
 * addresses 0x00..0xFF.  Only the registers the driver touches.
 */
#define T1S_MMS1_MAC_ID 0x00010000     /* RO 0x54314D02 */
#define T1S_MMS1_MAC_CTRL 0x00010001   /* .0 tx_en .1 rx_en .2 fdx .4 promisc .5 drop_echo */
#define T1S_MAC_CTRL_TXEN BIT(0)
#define T1S_MAC_CTRL_RXEN BIT(1)
#define T1S_MAC_CTRL_PROMISC BIT(4)
#define T1S_MMS1_MAC_ADDR_L 0x00010002 /* addr[31:0]; addr[47:40] = first octet on the wire */
#define T1S_MMS1_MAC_ADDR_H 0x00010003 /* .15:0 addr[47:32] */
#define T1S_MMS1_MAX_FRAME 0x00010004  /* .15:0 longest frame DA..FCS accepted, reset 1518 */
#define T1S_MAX_FRAME 1522             /* 1518 + 4 byte 802.1Q tag */
#define T1S_MMS1_MCAST_HASH_L 0x00010005
#define T1S_MMS1_MCAST_HASH_H 0x00010006
#define T1S_MMS1_MAC_CAP 0x00010007
#define T1S_MMS1_MAC_RXCFG 0x0001000A  /* .0 RXFCSP: 1 = received frames keep pad + FCS (reset 1); absent = reads 0 */
#define T1S_MAC_RXCFG_RXFCSP BIT(0)
#define T1S_MMS1_TS_CFG 0x00010016 /* .7 FTSE .6 FTSS (t1s_ptp.c) */

/* MMS15 = SPI vendor registers (TC6 v1.1 9.1 Table 6: MMS 10..15 vendor
 * specific; tsnlab/t1s #490).  A chip without it reads 0.
 */
#define T1S_MMS15_VS_SPISTS 0x000F0000 /* W1C, reset 0 */
/* .0 XRMISS, sticky, write 1 to clear: a direct-window read (MMS 1..4,
 * MMS 0 0xFF00.., MMS 0 MAC aliases) left before the MAC / PHY value reached
 * the SPI side and returned 0; with CONFIG0.PROTE 1 that word also went out
 * with a wrong complement.  Does not happen in the documented SCK range.
 */
#define T1S_VS_SPISTS_XRMISS BIT(0)

#define T1S_DEF_SPI_HZ 12500000u
#define T1S_CS_SETUP_NS 20u /* datasheet 5 tCSS min: CSn low to first SCK rise */
#define T1S_DEF_NODE_ID 1u

int t1s_oaspi_probe_cfg(struct lan865x_priv* priv, struct spi_device* spi);
int t1s_oaspi_chip_init(struct oa_tc6* tc6);
int t1s_oaspi_set_macaddr(struct lan865x_priv* priv, const u8* mac);
int t1s_oaspi_mac_enable(struct lan865x_priv* priv, bool en);
void t1s_oaspi_set_rx_mode(struct lan865x_priv* priv);
ssize_t t1s_oaspi_regdump(struct lan865x_priv* priv, char* buf);

/* MAC statistics MMS1 0x40..0x5A (statistics 0..26 of the chip register
 * map), read and accumulated by the monitor work
 */
#define T1S_MMS1_STAT0 0x00010040
/* indices into priv->t1s_stats used by the TX stall / replay checks */
#define T1S_STAT_TX_OK 0     /* 0x40 aFramesTransmittedOK */
#define T1S_STAT_TX_XSCOL 5  /* 0x45 aFramesAbortedDueToXSColls */
#define T1S_STAT_TX_INTERR 6 /* 0x46 aFramesLostDueToIntMACXmitError */
extern const char t1s_oaspi_stat_names[][32];
void t1s_oaspi_poll_stats(struct lan865x_priv* priv);

/* t1s_ptp.c: PTP clock + frame timestamps (TIMESTAMP=0 build) */
struct ifreq;
struct sk_buff;
struct kernel_ethtool_ts_info;
int t1s_ptp_chip_init(struct oa_tc6* tc6, struct lan865x_priv* priv);
int t1s_ptp_init(struct lan865x_priv* priv);
void t1s_ptp_exit(struct lan865x_priv* priv);
u8 t1s_ptp_tx_request(struct lan865x_priv* priv, struct sk_buff* skb);
void t1s_ptp_tx_cancel(struct lan865x_priv* priv, u8 slot);
int t1s_ptp_get_ts_info(struct lan865x_priv* priv, struct kernel_ethtool_ts_info* info);
int t1s_ptp_hwtstamp_get(struct lan865x_priv* priv, struct ifreq* ifr);
int t1s_ptp_hwtstamp_set(struct lan865x_priv* priv, struct ifreq* ifr);
ssize_t t1s_ptp_stats(struct lan865x_priv* priv, char* buf, ssize_t n);

#endif /* T1S_OASPI_H */
