/* Unit test: debug channel frames (XR_DBG after hello, T30_DBG_OUT to the hook) */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "core/bridge_core.h"

static uint32_t ms = 1000;
static uint8_t sent[64][16];
static int nsent, sent_len[64];
static char out[512];
static uint16_t lastp;

static void w(const uint8_t *b, int l)
{
	if (nsent < 64) {
		sent_len[nsent] = l;
		memcpy(sent[nsent++], b, l < 16 ? l : 16);
	}
}
static int mcu(uint8_t c, uint8_t v) { (void)c; (void)v; return 0; }
static void pw(int on) { (void)on; }
static uint32_t mil(void) { return ms; }
static void lg(const char *f, ...) { (void)f; }
static void dbg(const uint8_t *p, int l, uint16_t param)
{
	strncat(out, (const char *)p, l);
	lastp = param;
}

static int fails;
static void expect(const char *what, int ok)
{
	if (!ok)
		fails++;
	printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
}

static int sent_cmd(uint8_t cmd, uint16_t param)
{
	int i;

	for (i = 0; i < nsent; i++)
		if (sent[i][6] == cmd && (sent[i][10] | sent[i][11] << 8) == param)
			return 1;
	return 0;
}

static int mk(uint8_t *o, uint8_t cmd, uint16_t param, const char *p)
{
	int pl = p ? (int)strlen(p) : 0;

	memset(o, 0, 12);
	o[0] = 0xaa; o[1] = 0x55; o[2] = 0xaa; o[3] = 0x55;
	o[4] = pl; o[5] = pl >> 8; o[6] = cmd; o[7] = 0x01;
	o[10] = param; o[11] = param >> 8;
	if (pl)
		memcpy(o + 12, p, pl);
	return 12 + pl;
}

int main(void)
{
	static struct bridge_hal h;
	uint8_t f[300];
	int n;

	h.t30_write = w; h.mcu_send = mcu; h.t30_power = pw; h.millis = mil;
	h.log = lg; h.dbg_out = dbg;
	bridge_init(&h, 0);

	bridge_t30_dbg_boot(BR_DBG_OP_KMSG_ALL);
	ms += 100;
	n = mk(f, T30_HELLO, 0, NULL);
	bridge_t30_rx(f, n);
	expect("kmsg request sent after hello", sent_cmd(XR_DBG, BR_DBG_OP_KMSG_ALL));

	nsent = 0;
	bridge_t30_dbg(BR_DBG_OP_EXEC, "uptime");
	expect("exec request carries the command",
	       sent_cmd(XR_DBG, BR_DBG_OP_EXEC) && !memcmp(sent[0] + 12, "upti", 4));

	ms += 10;
	n = mk(f, T30_DBG_OUT, 1, "12.3 4.5\n");
	bridge_t30_rx(f, n);
	n = mk(f, T30_DBG_OUT, 2 | BR_DBG_LAST, "exit 0");
	bridge_t30_rx(f, n);
	expect("output chunks reach the hook in order", !strcmp(out, "12.3 4.5\nexit 0"));
	expect("last chunk flagged", lastp & BR_DBG_LAST);

	nsent = 0;
	bridge_t30_dbg(BR_DBG_OP_RECOVER, "wipe");
	expect("recover request carries the word wipe",
	       sent_cmd(XR_DBG, BR_DBG_OP_RECOVER) && sent_len[0] == 16 &&
	       !memcmp(sent[0] + 12, "wipe", 4));

	bridge_t30_dbg_boot(0);
	nsent = 0;
	ms += 10;
	n = mk(f, T30_HELLO, 0, NULL);
	bridge_t30_rx(f, n);
	expect("no request after hello when off", !sent_cmd(XR_DBG, BR_DBG_OP_KMSG_ALL));

	printf(fails ? "T30 DBG: %d FAIL\n" : "T30 DBG PASS\n", fails);
	return fails != 0;
}
