# 10Base-T1S Raspberry Linux Module Driver

This document describes how to build and deploy the Microchip LAN865x 10BASE-T1S MAC-PHY driver on Raspberry Pi (RPi4 / RPi5).

# 1. Prerequisites
Linux packages (on host PC)

Make sure the following packages are installed:

```bash
$ sudo apt update
$ sudo apt install -y build-essential git bc bison flex libssl-dev \
    libncurses5-dev libncursesw5-dev dwarves device-tree-compiler
```

Kernel source or headers

You need the kernel source tree or headers that match your target Raspberry Pi kernel.

```bash
$ git clone -b rpi-6.6.y --depth=1 https://github.com/raspberrypi/linux ~/rpi-linux
$ cd ~/rpi-linux
$ make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- bcm2711_defconfig
$ make -j$(nproc) ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- Image modules dtbs
$ make -j$(nproc) ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- INSTALL_MOD_PATH=~/modules modules_install
# You need to transfer the compiled kernel to the Raspberry Pi board and boot it.
# Ref: https://www.raspberrypi.com/documentation/computers/linux_kernel.html
```

# 2. Environment Variables

Define kernel source directory depending on your board.

For RPi4
```bash
export RPI4_KERNEL_DIR=/home/you/workspace/rpi4/rpi-linux
```

For RPi5
```bash
export RPI5_KERNEL_DIR=/home/you/workspace/rpi5/rpi-linux
```

These are referenced in the Makefile (KERNEL_DIR).

# 3. Build the Driver
Options

BOARD=rpi4 or BOARD=rpi5 (default is rpi4)

MACADDR=xx:xx:xx:xx:xx:xx → Use fixed MAC

MACADDR=none → Random MAC (runtime)

DISABLE_DIPSWITCH=1 → Disable DIP switch extension

TIMESTAMP=1 or TIMESTAMP=0 (default is 1) → `TIMESTAMP=1` is the LAN8650/1 build (frame timestamps, LAN865x PTP).
**The TSN Lab T1S chip (`t1s-oaspi`) needs `TIMESTAMP=0`** (it has its own PTP clock and timestamp handling in that build); a
`TIMESTAMP=1` build does not probe it (dmesg: `t1s-oaspi needs a TIMESTAMP=0 build`). The LAN8650/1 run on both builds.

Examples
```bash
# Build for Raspberry Pi 4, default MAC, DIP switch enabled
$ make BOARD=rpi4
```
or BOARD=rpi4 is omittable
```bash
# Build for Raspberry Pi 4, default MAC, DIP switch enabled
$ make
```

```bash
# Build for Raspberry Pi 4 with fixed MAC
$ make BOARD=rpi4 MACADDR="de:ad:be:ef:12:34"
```
```bash
# Build with random MAC, DIP switch enabled
$ make BOARD=rpi4 MACADDR=none
```
```bash
# Build with default MAC, DIP switch disabled
$ make BOARD=rpi4 DISABLE_DIPSWITCH=1
```
```bash
# Build for Raspberry Pi 5 and the TSN Lab T1S chip (t1s-oaspi)
$ make BOARD=rpi5 TIMESTAMP=0
```

The result is:

lan865x.ko

# 4. Device Tree Overlay (DTS)

A sample overlay source is provided: lan8650-overlay.dts

Compile overlay device tree
```bash
# rpi4
$ dtc -@ -I dts -O dtb -o lan8650.dtbo lan8650-overlay-rpi4.dts

# rpi5
$ dtc -@ -I dts -O dtb -o lan8650.dtbo lan8650-overlay-rpi5.dts
```

Deploy overlay

Copy the compiled file into overlay directory:

```bash
$ sudo cp lan8650.dtbo /boot/firmware/overlays/
```

Update config.txt

```bash
$ sudo nano /boot/firmware/config.txt
```

Enable spi and i2c
```bash
# Uncomment some or all of these to enable the optional hardware interfaces
dtparam=i2c_arm=on
#dtparam=i2s=on
dtparam=spi=on
```

Set the overlay device tree
```bash
[all]
dtoverlay=lan8650
```

Reboot:
```bash
$ sudo reboot
```

<!--
Check device environment

spi device info
```bash
$ source tools/show-spi.sh

DEV      DRIVER       MODE   MAX_HZ       IRQ     DT_NODE
spi0.0   driver                           -       /sys/firmware/devicetree/base/soc/spi@7e204000/ethernet@0
spi0.1   spidev                           -       /sys/firmware/devicetree/base/soc/spi@7e204000/spidev@1
```

i2c device info
```bash
$ sudo apt-get update
$ sudo apt-get install i2c-tools
$ i2cdetect -l
i2c-1   unknown         bcm2835 (i2c@7e804000)                  N/A
i2c-20  unknown         fef04500.i2c                            N/A
i2c-21  unknown         fef09500.i2c                            N/A
$ sudo i2cget -y 1 0x43 0x0f
<pin node_id>
```
-->

### SPI clock

| MAC-PHY | SPI clock |
|---|---|
| LAN8650/1 | 25 MHz (set by the driver) |
| t1s-oaspi | **default 12.5 MHz, maximum 25 MHz** — `spi-max-frequency` in the device tree node, or the module parameter `t1s_spi_hz=<Hz>` (it wins over the device tree) |

12.5 MHz is enough for the 10 Mb/s line: with 64-byte chunks the SPI carries 12.5 MHz x 64 / 68 = 11.8 Mb/s of frame data in each
direction (full duplex SPI), more than the 10 Mb/s of the line. 25 MHz gives more margin for control traffic and timestamps.

### SPI timing (t1s-oaspi)

| Requirement | Value | Where it is set |
|---|---|---|
| SPI mode | 0 (CPOL 0, CPHA 0) | driver |
| CSn low to first SCK rising edge (tCSS) | **at least 20 ns** | `spi-cs-setup-delay-ns` in the device tree node, else the driver sets 20 ns (`spi->cs_setup`). A device tree value below 20 ns is used as given, with a warning in the kernel log |

The T1S chip timing is closed for this setup time (tsnlab/t1s #629); a host that starts SCK sooner after CSn falls is outside it.
The Linux SPI core applies the delay after it drives CSn low (GPIO chip select) or passes it to a controller that times CSn
itself. Check it on a new host or controller with a scope: CSn falling edge to the first SCK rising edge.

### Transmit FCS check (t1s-oaspi)

With `CONFIG0.TXFCSVE` (OPEN Alliance TC6 v1.1) the host appends the FCS to every transmitted frame and the MAC-PHY checks it, so a
frame corrupted between the host and the MAC-PHY is not sent with a newly computed (good) FCS. **On by default where it works**
(`TIMESTAMP=0` build and a MAC-PHY with `STDCAP.TXFCSVC = 1`, e.g. the TSN Lab T1S chip).

Why on by default: without a host FCS the MAC-PHY cannot tell a frame corrupted on the SPI (for example one SCK edge too many inside
a chunk shifts every following bit) from a good one, and sends it with a new, good FCS - the receiver cannot see it. The T1S chip
has a deliberate deviation from TC6 v1.1 7.5.1 / 7.5.2 for that case: with `TXFCSVE = 0` it drops a frame whose last chunk
was followed by a header parity error (`STATUS0.HDRE`) or a CSn cut (`LOFE`) in the same CSn. That catches only some of the
corrupted frames, and the dropped frame is lost: the driver
does not send it again, because it may already have been sent (TC6 7.5.1 treats it as completed). With `TXFCSVE = 1` the
MAC-PHY checks every frame against the host FCS, drops the corrupted ones (`STATUS0.TXFCSE`) and commits a good one as soon as
its last chunk is in, as TC6 7.5.1 / 7.5.2 expect.

- Module parameter `t1s_txfcs`: `-1` (default) on where available, else quietly off; `1` on, with a warning if not available;
  `0` off. Later with `ethtool --set-priv-flags <if> tx-fcs-check on|off` (only while the interface is down);
  `ethtool --show-priv-flags <if>` shows the state.
- Only when the MAC-PHY reports `STDCAP.TXFCSVC = 1` (LAN8650/1: 0, so off) and only in the `TIMESTAMP=0` build - the build the
  T1S chip needs anyway (see 3. Build the Driver; the `TIMESTAMP=1` build is for the LAN8650/1). Asked for explicitly (`t1s_txfcs=1` or ethtool) where it is not
  available, the driver logs a warning and keeps it off (ethtool returns `EOPNOTSUPP`).
- When on, the driver pads short frames to 60 bytes and appends the CRC-32 FCS. A frame the MAC-PHY finds with a bad FCS sets
  `STATUS0.TXFCSE`: counted in `ethtool -S <if>` as `oa_tx_fcs_errors` and logged (rate limited).

### TX stall detection

- Every `stats_ms` (default 100 ms) the driver checks the transmit path. It reports a stall when a frame is waiting to be sent,
  the MAC-PHY reports no transmit credits, and no frame has finished for `tx_stall_ms` (default 2000 ms). It then recovers
  as set by `recovery_mode` (default: MAC-PHY reset and reconfiguration). Counted in `ethtool -S <if>` as
  `drv_tx_stall_detected` and `drv_recovery_*`.
- Detection needs a frame waiting in the driver. If transmission stops while nothing more is queued, the stall is found at
  the next transmit attempt: within about the time to the next frame plus `tx_stall_ms`. When the neighbour entry of the
  peer has failed (no ARP reply, because nothing goes out), the next frame is an ARP retry, so the bound is about the ARP
  retry interval plus `tx_stall_ms` (about 31 s measured with the defaults).
- The transmit credits cannot show a frame that is still inside the MAC-PHY (t1s-oaspi returns them as soon as the frame is
  in its MAC transmit buffer), so the driver does not detect that case on its own.

### SPI vendor status (t1s-oaspi)

- `VS_SPISTS` (MMS 15 0x0000, write 1 to clear) bit 0 `XRMISS` is set when a register read through a direct window (MMS 1..4,
  MMS 0 0xFF00.., MMS 0 MAC aliases) returned 0 because the value had not reached the SPI side yet. With `CONFIG0.PROTE` 1 that
  read also came back with a wrong complement. It does not happen within the documented SPI clock range; if it reads 1, a register
  value the driver read may be wrong - check the SPI clock. Shown in the `regdump` sysfs file (reading does not clear it). A chip without this
  register reads 0.

# 5. Clean

```bash
make clean
```

# 6. Load/Unload the Driver

```bash
$ sudo insmod lan865x.ko
```
Check the driver's probing logs

```bash
$ dmesg | tail -n 20

### dmesg Log (LAN8650 Probe)
| Timestamp      | Message                                                                 |
|----------------|-------------------------------------------------------------------------|
| 1636.011154    | lan8650 spi0.0: >>> probe start (bus=0, cs=0, max_hz=25000000, mode=7)  |
| 1636.011207    | lan865x: requesting IRQ 56                                              |
| 1636.011222    | oa_tc6_sw_reset_macphy: starting soft reset                             |
| 1636.011251    | oa_tc6_sw_reset_macphy: wrote RESET=0x00000001                          |
| 1636.011269    | oa_tc6_sw_reset_macphy: reset complete, STATUS0=0x00000040              |
| 1636.011287    | oa_tc6_sw_reset_macphy: cleared STATUS0=0x00000040                      |
| 1636.214509    | Generic PHY spi0.0:00: attached PHY driver (mii_bus:phy_addr=spi0.0:00, irq=POLL) |
| 1636.215653    | lan8650 spi0.0: Using build-time MAC d0:d1:95:30:23:00                  |
| 1636.215793    | lan8650 spi0.0: DIPSW: NodeID=14 (from raw=0xe4)                        |
| 1636.215800    | lan865x: set_nodeid=14 (regval=0x0000080e)                              |
| 1636.215811    | lan8650 spi0.0: MAC updated with NodeID=14 -> d0:d1:95:30:23:0e         |
| 1636.216179    | lan8650 spi0.0: LAN865x registered with MAC d0:d1:95:30:23:0e           |
```

Check the loaded driver
```bash
$ sudo lsmod | grep lan865x
```

Remove the loaded driver
```bash
$ sudo rmmod lan865x
```

Check the driver's unloading logs
```bash
$ dmesg | tail -n 20
### dmesg Log (LAN8650 Remove)
| Timestamp    | Message                                                                 |
|--------------|-------------------------------------------------------------------------|
| 1777.964069  | lan8650 spi0.0: lan865x: remove start                                   |
| 1777.964100  | lan8650 spi0.0: lan865x: unregistering netdev eth1                      |
| 1777.964110  | lan8650 spi0.0: lan865x: MAC before unregister d0:d1:95:30:23:0e        |
| 1777.988594  | lan8650 spi0.0: lan865x: MAC after unregister d0:d1:95:30:23:0e         |
| 1777.988624  | lan8650 spi0.0: lan865x: calling oa_tc6_exit                            |
| 1777.991729  | lan8650 spi0.0: lan865x: calling free_netdev                            |
| 1777.991746  | lan8650 spi0.0: lan865x: MAC before free d0:d1:95:30:23:0e              |
| 1777.991794  | lan8650 spi0.0: lan865x: remove finished                                |
```
