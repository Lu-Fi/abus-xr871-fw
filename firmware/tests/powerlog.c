/*
 * Unit test for the power log (flash ring at BR_PL_BASE, request 0xd7):
 *   - a cold boot writes a boot record, other wake sources do not;
 *   - on battery: one low record per % at or below BR_PL_SNAP_SOC, none
 *     on USB, re-armed by USB;
 *   - the low-battery shutdown writes its record before {0x24} goes out;
 *   - after a power cut (new bridge_init, same flash) the records are read
 *     back, newest first, through 0xd7;
 *   - the ring crosses into the second sector and back (erasing it), keeps
 *     the sequence, and never touches flash outside the two sectors;
 *   - every USB change (and the first USB answer after boot) writes a
 *     USB record, a repeated value does not;
 *   - the boot record carries the reset cause from bridge_reset_info();
 *   - an echo of the reply (param 1) is not answered;
 *   - without flash hooks nothing is written and 0xd7 answers 0 records.
 *
 * Build: cc -Wall -Wextra -I.. -o powerlog powerlog.c ../core/bridge_core.c ../core/fw_update.c
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "core/bridge_core.h"

#define FL 0x200000
static uint8_t flash[FL], shadow[FL];
static uint32_t ms = 1000;
static int fails, n_erase, shutdown_sent, rec_before_shutdown;
static uint8_t rep[400];
static int rep_n = -1, rep_len;
static const struct bridge_stats *S;

static int frd(uint32_t a, void *b, uint32_t n)
{
	if (a >= FL || n > FL - a)
		return -1;
	memcpy(b, flash + a, n);
	return 0;
}

static int fer(uint32_t a)
{
	if ((a & 0xfff) || a >= FL)
		return -1;
	memset(flash + a, 0xff, 0x1000);
	n_erase++;
	return 0;
}

static int fwr(uint32_t a, const void *b, uint32_t n)
{
	const uint8_t *p = b;
	uint32_t i;

	if (a >= FL || n > FL - a)
		return -1;
	for (i = 0; i < n; i++)
		flash[a + i] &= p[i];
	return 0;
}

static void w(const uint8_t *b, int l)
{
	if (l >= BR_HDR_LEN && b[6] == T30_POWERLOG && l <= (int)sizeof(rep)) {
		rep_n = b[10] | b[11] << 8;
		rep_len = (b[4] | b[5] << 8);
		memcpy(rep, b + BR_HDR_LEN, l - BR_HDR_LEN);
	}
}

static int mcu(uint8_t c, uint8_t v)
{
	(void)v;
	if (c == MCU_LOW_POWER) {
		shutdown_sent++;
		rec_before_shutdown = S && S->pl_writes > 0;
	}
	return 0;
}

static void pw(int on) { (void)on; }
static uint32_t mil(void) { return ms; }
static void lg(const char *f, ...) { (void)f; }

static void expect(const char *what, int ok)
{
	if (!ok)
		fails++;
	printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
}

static void t30_cmd(uint8_t cmd, uint16_t param)
{
	uint8_t f[12] = { 0xaa, 0x55, 0xaa, 0x55, 0, 0, cmd, 0x01, 0, 0,
			  param & 0xff, param >> 8 };

	bridge_t30_rx(f, sizeof(f));
}

static uint32_t le32(const uint8_t *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
}

static void query(void)
{
	rep_n = -1;
	t30_cmd(T30_POWERLOG, 0);
}

static int count_valid(void)
{
	int i, n = 0;

	for (i = 0; i < BR_PL_SLOTS; i++)
		if (le32(flash + BR_PL_BASE + i * BR_PL_REC) == BR_PL_MAGIC)
			n++;
	return n;
}

int main(void)
{
	struct bridge_hal h;
	int i, outside = 0;
	uint32_t s1;

	memset(flash, 0xff, sizeof(flash));
	for (i = 0; i < (int)BR_PL_BASE; i++)
		flash[i] = (uint8_t)(i * 7);	/* "used" flash below the log */
	memcpy(shadow, flash, sizeof(flash));
	memset(&h, 0, sizeof(h));
	h.t30_write = w; h.mcu_send = mcu; h.t30_power = pw; h.millis = mil;
	h.log = lg; h.flash_read = frd; h.flash_erase4k = fer; h.flash_write = fwr;

	bridge_init(&h, BR_WAKE_PIR);
	S = bridge_stats();
	expect("non-cold boot: no record", count_valid() == 0);
	bridge_init(&h, BR_WAKE_COLD);
	expect("cold boot: one boot record with wake reason cold", count_valid() == 1 &&
	       flash[BR_PL_BASE + 8] == BR_PL_T_BOOT && flash[BR_PL_BASE + 28] == (BR_WAKE_COLD & 0xff));

	expect("boot record without bridge_reset_info: cause unknown, wakes field 0",
	       flash[BR_PL_BASE + 16] == BR_RST_UNKNOWN && le32(flash + BR_PL_BASE + 16) == 0);

	/* first USB answer after boot, then a repeat: one USB record */
	bridge_mcu_rx(MCU_Q_STATE1, 1);
	bridge_mcu_rx(MCU_EV_USB, 1);
	expect("USB known after boot: one USB record (type 4, usb 1), repeat ignored",
	       count_valid() == 2 && flash[BR_PL_BASE + BR_PL_REC + 8] == BR_PL_T_USB &&
	       flash[BR_PL_BASE + BR_PL_REC + 24] == 1);

	/* on USB: no snapshots */
	for (i = 10; i >= 1; i--)
		bridge_battery(i, 3500, 60, -1);
	expect("on USB: no low records", count_valid() == 2);

	/* on battery: one per % at or below BR_PL_SNAP_SOC, then the shutdown */
	bridge_mcu_rx(MCU_EV_USB, 0);
	bridge_battery(8, 3700, 300, -1);
	bridge_battery(5, 3650, 120, -1);
	bridge_battery(5, 3650, 120, -1);
	bridge_battery(6, 3660, 120, -1);	/* bounce up: nothing */
	bridge_battery(4, 3620, 90, -1);
	bridge_battery(3, 3590, 60, -1);
	bridge_battery(2, 3550, 40, -1);
	expect("USB out: USB record (usb 0) with the battery of the moment",
	       flash[BR_PL_BASE + 2 * BR_PL_REC + 8] == BR_PL_T_USB &&
	       flash[BR_PL_BASE + 2 * BR_PL_REC + 24] == 0 &&
	       flash[BR_PL_BASE + 2 * BR_PL_REC + 9] == 1);
	expect("battery 8..2 %: records at 5, 4, 3, 2 (one each)", count_valid() == 7);
	bridge_battery(1, 3480, 20, -1);
	bridge_battery(1, 3470, 20, -1);
	bridge_battery(1, 3460, 20, -1);
	expect("{0x24} sent once", shutdown_sent == 1);
	expect("shutdown record written before {0x24}", rec_before_shutdown);
	query();
	expect("0xd7: newest is the shutdown record (type 3, 1 %, 3460 mV, usb 0)",
	       rep_n >= 1 && rep[8] == BR_PL_T_SHUTDOWN && rep[9] == 1 &&
	       (rep[10] | rep[11] << 8) == 3460 && rep[24] == 0 && rep[25] == BR_LOWBAT_READS);
	s1 = le32(rep + 4);

	/* power cut: RAM gone, flash stays; the port reports a reset with a
	 * fault in the previous run (as from the XR871 RAM crash record) */
	ms = 500;
	bridge_reset_info(BR_RST_RESET, 3, 7);
	bridge_init(&h, BR_WAKE_COLD);
	query();
	expect("boot record: reset cause 2, fault 3, boot 7",
	       rep_n >= 1 && rep[16] == BR_RST_RESET && rep[17] == 3 &&
	       (rep[18] | rep[19] << 8) == 7 && le32(rep + 20) == 0);
	expect("after the power cut: 0xd7 lists boot, shutdown, low 1 %... newest first",
	       rep_n == 7 && rep[8] == BR_PL_T_BOOT && le32(rep + 4) == s1 + 1 &&
	       rep[BR_PL_REC + 8] == BR_PL_T_SHUTDOWN && le32(rep + BR_PL_REC + 4) == s1 &&
	       rep[2 * BR_PL_REC + 8] == BR_PL_T_LOW && rep[2 * BR_PL_REC + 9] == 1);
	expect("0xd7 payload = 7 records", rep_len == 7 * BR_PL_REC);

	/* fill the ring: cross into sector 2, then back into sector 1 (erase) */
	n_erase = 0;
	for (i = 0; i < 600; i++) {
		bridge_mcu_rx(MCU_EV_USB, 1);
		bridge_battery(50, 3800, -1, -1);
		bridge_mcu_rx(MCU_EV_USB, 0);
		bridge_battery(5, 3650, -1, -1);
	}
	expect("ring wrapped twice: each sector erased when re-entered (>= 3 erases)", n_erase >= 3);
	query();
	expect("after the wrap: newest first, sequence descending by 1",
	       rep_n == 7 && le32(rep + 4) == le32(rep + BR_PL_REC + 4) + 1 &&
	       le32(rep + 6 * BR_PL_REC + 4) + 6 == le32(rep + 4));
	bridge_init(&h, BR_WAKE_PIR);
	query();
	expect("after the wrap + reboot: the newest record is found again",
	       rep_n == 7 && rep[8] == BR_PL_T_LOW);
	for (i = 0; i < (int)BR_PL_BASE; i++)
		if (flash[i] != shadow[i])
			outside++;
	for (i = (int)(BR_PL_BASE + BR_PL_SLOTS * BR_PL_REC); i < FL; i++)
		if (flash[i] != 0xff)
			outside++;
	expect("no flash byte outside the two log sectors changed", outside == 0);

	/* an echoed reply (param 1, old xr871d) is not answered */
	rep_n = -1;
	t30_cmd(T30_POWERLOG, 1);
	expect("0xd7 with param 1 (echo): no reply, no ping-pong", rep_n == -1);

	/* no flash hooks */
	h.flash_read = NULL; h.flash_erase4k = NULL; h.flash_write = NULL;
	bridge_init(&h, BR_WAKE_COLD);
	query();
	expect("no flash hooks: 0xd7 answers 0 records", rep_n == 0 && S->pl_writes == 0);

	printf("powerlog: %s\n", fails ? "FAIL" : "PASS");
	return fails != 0;
}
