/* Unit test: SPI frame CRC (table) and short transfers (SPIF_CAP_SHORT, ap50):
 * caps in the info frame, a frame cut by a short transfer is resent, the old
 * fixed link (no caps) is unchanged.
 * Build: cc -Wall -Wextra -I.. -o spi_short spi_short.c ../core/bridge_core.c ../core/fw_update.c */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "core/bridge_core.h"
#include "core/spi_frame.h"

static uint32_t ms = 1000;

static void w(const uint8_t *b, int l) { (void)b; (void)l; }
static int mcu(uint8_t c, uint8_t v) { (void)c; (void)v; return 0; }
static void pw(int on) { (void)on; }
static uint32_t mil(void) { return ms; }
static void lg(const char *f, ...) { (void)f; }
static void wtx(const uint8_t *f, int len) { (void)f; (void)len; }
static int wst(uint8_t *mac, int8_t *rssi)
{
	memset(mac, 0x42, 6);
	*rssi = -30;
	return 1;
}

static int fails;
static void expect(const char *what, int ok)
{
	if (!ok)
		fails++;
	printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
}

static void t30_cmd(uint8_t cmd, uint16_t param)
{
	uint8_t f[12] = { 0xaa, 0x55, 0xaa, 0x55, 0, 0, cmd, 0x01, 0, 0, (uint8_t)param, (uint8_t)(param >> 8) };

	bridge_t30_rx(f, sizeof(f));
}

static int eth(uint8_t *f, int len, uint8_t tag)
{
	memset(f, tag, len);
	memcpy(f, "\x02\x00\x5e\x10\x20\x30", 6);
	memcpy(f + 6, "\x02\x00\x5e\x10\x20\x31", 6);
	f[12] = 0x88; f[13] = 0xb5;
	return len;
}

/* the old bitwise CRC-16/CCITT-FALSE, reference for the table version */
static uint16_t crc_ref(const uint8_t *p, int n)
{
	uint16_t c = 0xffff;
	int i;

	while (n-- > 0) {
		c ^= (uint16_t)(*p++) << 8;
		for (i = 0; i < 8; i++)
			c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
	}
	return c;
}

int main(void)
{
	static struct bridge_hal h;
	static uint8_t f[SPIF_SIZE], t[SPIF_SIZE], e[1600];
	const struct bridge_stats *S;
	uint8_t type, flags;
	uint32_t re, down;
	int k, i, bad = 0;

	h.t30_write = w; h.mcu_send = mcu; h.t30_power = pw; h.millis = mil;
	h.log = lg; h.wifi_tx = wtx; h.wifi_tx_async = wtx; h.wifi_status = wst;
	bridge_init(&h, 0);
	t30_cmd(T30_HEARTBEAT, 0);
	S = bridge_stats();

	printf("CRC table:\n");
	{
		static uint8_t r[2048];
		uint32_t x = 12345;
		int len;

		for (i = 0; i < (int)sizeof(r); i++) {
			x = x * 1103515245u + 12345u;
			r[i] = (uint8_t)(x >> 16);
		}
		for (len = 0; len <= (int)sizeof(r); len += 97)
			bad += spif_crc16(r, len) != crc_ref(r, len);
		expect("table CRC = bitwise CRC (0..2048 bytes), check value 0x29b1",
		       !bad && spif_crc16((const uint8_t *)"123456789", 9) == 0x29b1);
	}

	printf("old fixed link (no caps):\n");
	bridge_spi_next(f);
	k = spif_parse(f, SPIF_SIZE, &type, &flags);
	expect("idle info is the old 8 bytes", type == SPIF_IDLE && k == SPIF_INFO_LEN);
	down = S->spi_eth_down;
	bridge_wifi_rx(e, eth(e, 1300, 0x10));
	bridge_spi_next(f);
	expect("frame popped when built (old behaviour)", S->spi_eth_down == down + 1);

	printf("short transfers (SPIF_CAP_SHORT):\n");
	bridge_spi_set_caps(SPIF_CAP_SHORT);
	bridge_spi_next(f);
	k = spif_parse(f, SPIF_SIZE, &type, &flags);
	expect("idle info carries the caps byte",
	       type == SPIF_IDLE && k == SPIF_INFO_LEN + 1 && f[SPIF_HDR + SPIF_INFO_CAPS] == SPIF_CAP_SHORT);
	spif_build(t, SPIF_IDLE, 0, 1, NULL, 0);
	bridge_spi_rx(t, SPIF_SHORT_SIZE);
	re = S->spi_resend;
	down = S->spi_eth_down;
	bridge_wifi_rx(e, eth(e, 1300, 0x20));
	bridge_spi_next(f);
	bridge_spi_rx(t, SPIF_SHORT_SIZE);		/* T30 clocked only 256 */
	expect("frame cut by a short transfer: counted, still queued",
	       S->spi_resend == re + 1 && S->spi_eth_down == down);
	bridge_spi_next(f);
	k = spif_parse(f, SPIF_SIZE, &type, &flags);
	expect("the same frame goes out again", type == SPIF_ETH && k == 1300 && f[SPIF_HDR + 100] == 0x20);
	bridge_spi_rx(t, SPIF_SIZE);
	expect("delivered once after a full transfer", S->spi_eth_down == down + 1);
	bridge_spi_next(f);
	k = spif_parse(f, SPIF_SIZE, &type, &flags);
	bridge_spi_rx(t, SPIF_SHORT_SIZE);
	expect("idle frame in a short transfer is no resend", type == SPIF_IDLE && S->spi_resend == re + 1);
	for (i = 0; i < 3; i++)
		bridge_wifi_rx(e, eth(e, 100, (uint8_t)(0x30 + i)));
	bridge_spi_next(f);
	k = spif_parse(f, SPIF_SIZE, &type, &flags);
	bridge_spi_rx(t, SPIF_SHORT_SIZE);
	expect("a small frame fits a short transfer, MORE set for the rest",
	       type == SPIF_ETH && k == 100 && (flags & SPIF_F_MORE) && S->spi_resend == re + 1);
	return fails ? 1 : 0;
}
