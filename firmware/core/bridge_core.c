/*
 * Portable protocol core, milestone 1 ("keep-alive"):
 *   - power the T30 and tell the MCU (like the stock firmware)
 *   - answer the T30 hello like the stock XR871 (0x85 / 0x40 / 0x80)
 *   - track the T30 heartbeat, but never power-cycle it: a stuck T30 is
 *     only reported (debug friendly; the stock firmware cycles after 6 s)
 *   - answer the MCU heartbeat and acknowledge MCU events with {0x0e, val}
 *   - log everything on the debug UART
 * plus sleep/wake: the T30 can ask to be switched off and is powered up
 * again on PIR, keys, Wake-on-LAN or a timer (see bridge_core.h),
 * plus the service extensions (0xd0..0xdc): status, MCU passthrough, GPIO
 * test, log/MCU-event forwarding and the application update.
 */
#include <string.h>
#include "bridge_core.h"
#include "fw_update.h"
#include "spi_frame.h"

#define CORE_VERSION "abus-xr871 core 4"

static const struct bridge_hal *H;
static struct bridge_stats S;
static uint32_t wake_src;
static uint32_t last_status_ms;

enum { ST_ON, ST_GRACE, ST_OFF };
static int st;
static uint32_t grace_until, wake_at, pending_wake;
static uint32_t reset_until, last_reset_ms, stall_ref_ms, stall_frames;
static int auto_reset = 1;
static int rail_wait;		/* reset_until is a wake delay, not a reset */
static uint32_t wake_rail_ms = BR_WAKE_RAIL_MS;	/* "t30 rail MS", not kept */
static uint32_t boot_hello;	/* S.t30_hello at the last power-on */
static int boot_retries;	/* power-cycles for a missing hello */
/* last wakes, logged at every T30 hello (the T30 syslog starts empty at
 * each wake, 2026-11-28: a portal polling port 80 woke camera 3 ~9x/h) */
#define BR_WAKE_HIST 16
static struct { uint32_t ms; uint16_t reason, port; uint8_t ip[4]; } wh[BR_WAKE_HIST];
static unsigned wh_count;
static uint16_t wake_port;	/* set by standby_rx just before a WLAN wake */
static uint8_t wake_ip[4];
static uint32_t probe_until;
static int probe_pin = -1;
static uint8_t t30_mac[6];
static int t30_mac_known;
static uint8_t t30_ip[4];	/* learnt from the T30's own IPv4 frames */
static int t30_ip_known;

static void wq_clear(void);
static void wake_hist_log(uint32_t now);
static void wake_hist_send(void);
static void pl_init(void);
static int pl_next = -1;	/* next free slot, -1 = no flash */
static uint32_t pl_seq;
static uint8_t pl_snap = 0xff;	/* lowest SOC already recorded on battery */
static uint8_t rst_cause, rst_fault;	/* bridge_reset_info(), kept over bridge_init */
static uint16_t rst_boots;
static void pl_write(uint8_t type);
static void pl_send(void);
static void usb_set(uint8_t val);
static void dhcp_poll(uint32_t now);
static void dhcp_reset(void);
static void gpio_release(void);
static uint8_t fwd;		/* BR_FWD_* enabled by the T30 */
static int rx_have = -1;	/* T30 frame bytes collected, -1 = hunting magic */

/* ---- T30 side --------------------------------------------------------- */

static void t30_send(uint8_t cmd, uint16_t param, const void *payload, uint16_t len)
{
	/* static: all core entry points run under the glue's core lock */
	static uint8_t f[BR_HDR_LEN + BR_MAX_PAYLOAD];

	if (len > sizeof(f) - BR_HDR_LEN)
		len = sizeof(f) - BR_HDR_LEN;
	memset(f, 0, sizeof(f));
	f[0] = 0xaa; f[1] = 0x55; f[2] = 0xaa; f[3] = 0x55;
	f[4] = len & 0xff; f[5] = len >> 8;
	f[6] = cmd;
	f[7] = 0x01;
	f[10] = param & 0xff; f[11] = param >> 8;
	if (len)
		memcpy(f + BR_HDR_LEN, payload, len);
	H->t30_write(f, BR_HDR_LEN + len);
}

static uint16_t dbg_boot_op;

void bridge_t30_dbg(uint16_t op, const char *arg)
{
	t30_send(XR_DBG, op, arg, arg ? (uint16_t)strlen(arg) : 0);
}

void bridge_t30_dbg_boot(uint16_t op)
{
	dbg_boot_op = op;
}

void bridge_t30_send(uint8_t cmd, uint16_t param, const void *payload, uint16_t len)
{
	t30_send(cmd, param, payload, len);
}

static void put_le64(uint8_t *p, uint64_t v)
{
	int i;

	for (i = 0; i < 8; i++)
		p[i] = (uint8_t)(v >> (8 * i));
}

static uint64_t get_le64(const uint8_t *p)
{
	uint64_t v = 0;
	int i;

	for (i = 7; i >= 0; i--)
		v = (v << 8) | p[i];
	return v;
}

/* 64-bit milliseconds: H->millis() wraps after 49.7 days, the XR871 runs
 * for months; bridge_poll keeps this up to date */
static uint64_t mono, wall_ms, wall_mono;
static uint32_t mono_last;
static int wall_ok;

static uint64_t mono_ms(void)
{
	uint32_t now = H->millis();

	mono += (uint32_t)(now - mono_last);
	mono_last = now;
	return mono;
}

static void put_le32(uint8_t *p, uint32_t v)
{
	p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24;
}

static void mcu_send(uint8_t cmd, uint8_t val);

/* ---- extensions -------------------------------------------------------- */

static void send_status(void)
{
	uint8_t p[BR_STATUS_LEN];
	uint32_t now = H->millis();
	int pct = -1, mv = -1, linked = 0;
	int8_t rssi = 0;
	uint8_t mac[6], st, run, ota;
	const uint32_t c[] = {
		S.t30_frames, S.t30_bad, S.t30_hb, S.mcu_rx, S.mcu_tx, S.mcu_tx_err,
		S.spi_frames, S.spi_bad, S.spi_eth_up, S.spi_eth_down, S.wifi_drop,
		S.log_dropped, S.sleeps, S.wakes, S.log_lines, S.mcu_events_fwd
	};
	unsigned i;

	memset(p, 0, sizeof(p));
	if (H->battery && H->battery(&pct, &mv) < 0)
		pct = mv = -1;
	if (H->wifi_status)
		linked = H->wifi_status(mac, &rssi) > 0;
	fwu_summary(&st, &run, &ota);
	p[0] = BR_STATUS_VERSION;
	p[1] = (H->wifi_status ? 0x01 : 0) | (linked ? 0x02 : 0) |
	       (pct >= 0 ? 0x04 : 0) | (S.t30_on ? 0x08 : 0);
	p[2] = pct >= 0 && pct <= 100 ? pct : 0xff;
	p[3] = (uint8_t)rssi;
	p[4] = mv > 0 ? mv & 0xff : 0;
	p[5] = mv > 0 ? (mv >> 8) & 0xff : 0;
	p[6] = S.mcu_version;
	p[7] = st;
	put_le32(p + 8, now);
	put_le32(p + 12, S.last_wake);
	for (i = 0; i < sizeof(c) / sizeof(c[0]); i++)
		put_le32(p + 16 + 4 * i, c[i]);
	/* 16 + 64 = 80 */
	p[80] = S.mcu_state1;
	p[81] = S.mcu_state2;
	p[82] = S.mcu_usb;
	p[83] = S.mcu_mainbat;
	p[84] = S.mcu_seen;
	p[85] = run;
	p[86] = ota;
	p[87] = fwd;
	/* 88..151: version "<core> <glue>", NUL padded */
	{
		const char *v = H->version ? H->version : "";
		size_t n = strlen(CORE_VERSION), m = strlen(v);

		memcpy(p + 88, CORE_VERSION, n);
		if (m) {
			if (m > BR_STATUS_VER_END - 88 - n - 2)
				m = BR_STATUS_VER_END - 88 - n - 2;
			p[88 + n] = ' ';
			memcpy(p + 89 + n, v, m);
		}
	}
	p[152] = S.t2e >= 0 && S.t2e < 0xffff ? S.t2e & 0xff : 0xff;
	p[153] = S.t2e >= 0 && S.t2e < 0xffff ? S.t2e >> 8 : 0xff;
	p[154] = S.t2f >= 0 && S.t2f < 0xffff ? S.t2f & 0xff : 0xff;
	p[155] = S.t2f >= 0 && S.t2f < 0xffff ? S.t2f >> 8 : 0xff;
	p[156] = S.chg_restarts & 0xff;
	p[157] = (S.chg_restarts >> 8) & 0xff;
	p[158] = S.lowbat_n;
	t30_send(T30_STATUS, BR_STATUS_VERSION, p, sizeof(p));
}

/* MCU messages the T30 may only send with the force flag: they would
 * switch the T30 itself (or the whole board) off */
static int mcu_dangerous(uint8_t cmd, uint8_t val)
{
	return (cmd == MCU_DSP_POWER && val != 0x07) || cmd == MCU_LOW_POWER;
}

static void mcu_passthrough(uint16_t param, const uint8_t *p, uint16_t plen)
{
	uint8_t cmd = param & 0xff, val = param >> 8, out[2] = { cmd, val };
	int force = plen >= 1 && (p[0] & 1);
	uint16_t r;

	if (mcu_dangerous(cmd, val) && !force) {
		H->log("mcu: passthrough {0x%02x,0x%02x} refused (needs force)\n", cmd, val);
		r = BR_E_DENIED;
	} else {
		uint32_t err = S.mcu_tx_err;

		H->log("mcu: passthrough {0x%02x,0x%02x}%s\n", cmd, val, force ? " (forced)" : "");
		mcu_send(cmd, val);
		r = S.mcu_tx_err != err ? BR_E_FAIL : 0;
	}
	t30_send(T30_MCU, r, out, 2);
}

/* ---- GPIO test ---- */

static struct {
	int active, port, pin, blink, level;
	uint32_t until, next;
	uint16_t half;
} G;

/* never driven, whatever the T30 asks: UART0 (console) PB0/1, flash PB2-7,
 * I2C0 PA4/5 (stock pinmux), MCU IRQ PA7, I2C1 PA8/9 (MCU + PMIC),
 * T30 power PA16, UART1 (T30) PA17/18, SPI1 PA19-22; XR871 has PA0-22,
 * PB0-7 */
int bridge_gpio_protected(int port, int pin)
{
	if (port != 0 || pin < 0 || pin > 22)
		return 1;
	switch (pin) {
	case 4: case 5: case 7: case 8: case 9:
	case 16: case 17: case 18: case 19: case 20: case 21: case 22:
		return 1;
	}
	return 0;
}

int bridge_gpio_busy(int port, int pin)
{
	return G.active && G.port == port && G.pin == pin;
}

static void gpio_release(void)
{
	if (!G.active)
		return;
	G.active = 0;
	if (H->gpio_test)
		H->gpio_test(G.port, G.pin, BR_GPIO_RELEASE);
	H->log("gpio: P%c%d released\n", 'A' + G.port, G.pin);
}

static void gpio_cmd(const uint8_t *p, uint16_t plen)
{
	int port, pin, mode, r = -1;
	uint32_t ms;
	uint16_t half;
	uint8_t echo[3];

	if (plen < 3) {
		t30_send(T30_GPIO, BR_E_FAIL, NULL, 0);
		return;
	}
	port = p[0];
	pin = p[1];
	mode = p[2];
	ms = plen >= 5 ? (uint32_t)(p[3] | p[4] << 8) : 0;
	half = plen >= 7 ? p[5] | p[6] << 8 : 0;
	if (!ms)
		ms = 30000;
	if (half < 50)
		half = 250;
	memcpy(echo, p, 3);
	if (bridge_gpio_protected(port, pin) || !H->gpio_test || mode > BR_GPIO_RELEASE) {
		H->log("gpio: P%c%d mode %d refused\n", 'A' + (port & 1), pin, mode);
		t30_send(T30_GPIO, BR_E_DENIED, echo, 3);
		return;
	}
	if (G.active && (G.port != port || G.pin != pin))
		gpio_release();		/* one test pin at a time */
	switch (mode) {
	case BR_GPIO_RELEASE:
		if (G.active)
			gpio_release();
		else
			H->gpio_test(port, pin, BR_GPIO_RELEASE);
		r = 0;
		break;
	case BR_GPIO_READ:
		G.active = 0;
		r = H->gpio_test(port, pin, BR_GPIO_READ);
		break;
	case BR_GPIO_LOW:
	case BR_GPIO_HIGH:
	case BR_GPIO_BLINK:
		r = H->gpio_test(port, pin, mode == BR_GPIO_BLINK ? BR_GPIO_HIGH : mode);
		if (r >= 0) {
			G.active = 1;
			G.port = port;
			G.pin = pin;
			G.blink = mode == BR_GPIO_BLINK;
			G.level = mode != BR_GPIO_LOW;
			G.half = half;
			G.until = H->millis() + ms;
			G.next = H->millis() + half;
			r = 0;
		}
		break;
	}
	H->log("gpio: P%c%d mode %d -> %d\n", 'A' + port, pin, mode, r);
	t30_send(T30_GPIO, r < 0 ? BR_E_FAIL : r, echo, 3);
}

static void gpio_poll(uint32_t now)
{
	if (!G.active)
		return;
	if ((int32_t)(now - G.until) >= 0) {
		gpio_release();		/* never leave a test level behind */
		return;
	}
	if (G.blink && (int32_t)(now - G.next) >= 0) {
		G.level = !G.level;
		G.next = now + G.half;
		H->gpio_test(G.port, G.pin, G.level ? BR_GPIO_HIGH : BR_GPIO_LOW);
	}
}

/* ---- log forwarding ---- */

#define LOGQ_SIZE 2048
static uint8_t logq[LOGQ_SIZE];
static unsigned logq_head, logq_used;	/* records: u8 len, bytes */
static uint32_t logq_dropped, log_tokens, log_refill_ms;
static uint16_t log_seq;

static int ci_has(const char *s, int n, const char *w)
{
	int i, j;

	for (i = 0; i < n; i++) {
		for (j = 0; w[j] && i + j < n; j++) {
			char c = s[i + j];

			if (c >= 'A' && c <= 'Z')
				c += 'a' - 'A';
			if (c != w[j])
				break;
		}
		if (!w[j])
			return 1;
	}
	return 0;
}

void bridge_log_capture(const char *line, int len)
{
	static const char withheld[] = "[log line withheld: credential keyword]";
	unsigned i, t;

	while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r'))
		len--;
	if (len <= 0)
		return;
	/* the core never logs secrets; this guards against future mistakes */
	/* also WPA handshake debug (hexdumps, key/nonce material) and network
	 * names: the owner's rule is no SSIDs or keys in any log */
	if (ci_has(line, len, "psk") || ci_has(line, len, "passw") ||
	    ci_has(line, len, "passphr") || ci_has(line, len, "pmk") ||
	    ci_has(line, len, "secret") || ci_has(line, len, "ssid") ||
	    ci_has(line, len, "hexdump") || ci_has(line, len, "ptk") ||
	    ci_has(line, len, "gtk") || ci_has(line, len, "nonce") ||
	    ci_has(line, len, "kck") || ci_has(line, len, "kek") ||
	    ci_has(line, len, "key")) {
		line = withheld;
		len = sizeof(withheld) - 1;
	}
	if (len > BR_LOG_MAX)
		len = BR_LOG_MAX;
	if (H && H->logq_lock)
		H->logq_lock(1);
	if (logq_used + 1 + len > LOGQ_SIZE) {
		logq_dropped++;		/* drop the newest: keeps the boot log */
	} else {
		t = (logq_head + logq_used) % LOGQ_SIZE;
		logq[t] = len;
		for (i = 0; i < (unsigned)len; i++)
			logq[(t + 1 + i) % LOGQ_SIZE] = line[i];
		logq_used += 1 + len;
	}
	if (H && H->logq_lock)
		H->logq_lock(0);
}

/*
 * At most 10 lines/s (burst 20) and one line per poll. The glue only has
 * the UART receive interrupt enabled while it waits in its receive call,
 * so while we transmit, T30 bytes pile up in the hardware FIFO: keep each
 * transmit short and never start one while a T30 frame is half received
 * or an update transfer is running (lines wait in the queue meanwhile).
 */
static void log_drain(uint32_t now)
{
	char line[BR_LOG_MAX + 40];
	int n, i, k;
	uint8_t fst, frun, fota;

	if (now - log_refill_ms >= 100) {
		log_tokens += (now - log_refill_ms) / 100;
		log_refill_ms = now;
		if (log_tokens > 20)
			log_tokens = 20;
	}
	fwu_summary(&fst, &frun, &fota);
	if (rx_have >= 0 || fst == FWU_RECEIVING)
		return;
	for (k = 0; k < 1 && log_tokens && st == ST_ON && (fwd & BR_FWD_LOG); k++) {
		uint32_t dropped;

		if (H->logq_lock)
			H->logq_lock(1);
		dropped = 0;
		n = 0;
		if (logq_used) {
			n = logq[logq_head];
			for (i = 0; i < n; i++)
				line[i] = logq[(logq_head + 1 + i) % LOGQ_SIZE];
			logq_head = (logq_head + 1 + n) % LOGQ_SIZE;
			logq_used -= 1 + n;
		} else {
			/* dropped lines came after everything that was queued */
			dropped = logq_dropped;
			logq_dropped = 0;
		}
		if (H->logq_lock)
			H->logq_lock(0);
		if (dropped) {
			S.log_dropped += dropped;
			memcpy(line, "[xr871: ", 8);
			n = 8;
			/* small itoa, no printf in the core */
			{
				char d[11];
				int m = 0;

				do {
					d[m++] = '0' + dropped % 10;
					dropped /= 10;
				} while (dropped);
				while (m)
					line[n++] = d[--m];
			}
			memcpy(line + n, " log lines dropped]", 19);
			n += 19;
		}
		if (!n)
			break;
		t30_send(XR_LOG, log_seq++, line, n);
		S.log_lines++;
		log_tokens--;
	}
}

static void mcu_forward(uint8_t cmd, uint8_t val)
{
	static uint32_t win_ms, win_n;
	uint32_t now = H->millis();
	uint8_t d = 0;

	if (!(fwd & BR_FWD_MCU) || st != ST_ON)
		return;
	if (now - win_ms >= 1000) {
		win_ms = now;
		win_n = 0;
	}
	if (++win_n > 20)
		return;		/* storm: at most 20 events/s */
	S.mcu_events_fwd++;
	t30_send(XR_MCU_EVENT, cmd | val << 8, &d, 1);
}

static void t30_handle(const uint8_t *b, int len)
{
	uint8_t cmd = b[6];
	uint16_t plen = b[4] | (b[5] << 8);
	uint16_t param = len >= BR_HDR_LEN ? (b[10] | (b[11] << 8)) : 0;
	uint32_t now = H->millis();
	uint8_t p[8];

	S.t30_frames++;
	switch (cmd) {
	case T30_HELLO:
		S.t30_hello++;
		if (dbg_boot_op)
			t30_send(XR_DBG, dbg_boot_op, NULL, 0);
		boot_retries = 0;
		fwd = 0;	/* a (re)started T30 application opts in again */
		S.led_req = 0;
		H->log("t30: hello (+%lu ms after power-on)\n",
		       (unsigned long)(now - S.t30_power_on_ms));
		wake_hist_log(now);
		put_le32(p, wake_src);
		t30_send(XR_WAKE_SRC, 0, p, 4);
		/* the T30's last NTP time counted on, 0 = unknown (the T30
		 * ignores values before 2020) */
		memset(p, 0, 8);
		if (wall_ok)
			put_le64(p, wall_ms + (mono_ms() - wall_mono));
		t30_send(XR_TIME, 0, p, 8);
		put_le32(p, 0);
		t30_send(XR_INFO, 0, p, 4);
		break;
	case T30_TIME:
		if (plen >= 8 && len >= BR_HDR_LEN + 8) {
			uint64_t v = get_le64(b + BR_HDR_LEN);

			if (v >= 1577836800000ULL) {
				wall_ms = v;
				wall_mono = mono_ms();
				wall_ok = 1;
			}
		}
		break;
	case T30_HEARTBEAT:
		if (!S.t30_hb) {
			S.t30_first_hb_ms = now;
			H->log("t30: first heartbeat after %lu ms\n",
			       (unsigned long)(now - S.t30_power_on_ms));
		}
		S.t30_hb++;
		S.t30_last_hb_ms = now;
		break;
	case T30_POWER:
		if (param == 0 && st == ST_ON) {
			uint32_t secs = 0;

			if (plen >= 4 && len >= BR_HDR_LEN + 4)
				secs = b[12] | b[13] << 8 | b[14] << 16 | (uint32_t)b[15] << 24;
			wake_at = secs ? now + secs * 1000 : 0;
			if (wake_at == 0 && secs)
				wake_at = 1;
			st = ST_GRACE;
			grace_until = now + BR_SLEEP_GRACE_MS;
			pending_wake = 0;
			t30_send(XR_POWER, BR_SLEEP_GRACE_MS, NULL, 0);
			H->log("t30: sleep request, timer %lu s, power off in %u ms\n",
			       (unsigned long)secs, BR_SLEEP_GRACE_MS);
		} else if (param == 1 && st == ST_GRACE) {
			st = ST_ON;
			H->log("t30: sleep request withdrawn\n");
		} else {
			H->log("t30: power request %u in state %d ignored\n", param, st);
		}
		break;
	case T30_WIFI_CFG: {
		int r = -1;

		if (plen >= 1 + 32 + 1 && b[12] <= 32 && b[12] > 0 && H->wifi_config) {
			uint8_t psk_len = b[12 + 33];

			if (psk_len <= 64 && plen >= 1 + 32 + 1 + psk_len)
				r = H->wifi_config(b + 13, b[12], b + 12 + 34, psk_len);
		}
		/* never log the credentials themselves */
		H->log("t30: wifi config (ssid %u bytes) -> %d\n", b[12], r);
		t30_send(T30_WIFI_CFG, (uint16_t)(r < 0 ? 0xffff : r), NULL, 0);
		break;
	}
	case T30_WIFI_AP:
	case T30_WIFI_STA:
	case T30_WIFI_SCAN: {
		int op = cmd == T30_WIFI_AP ? BR_WIFI_OP_AP :
			 cmd == T30_WIFI_STA ? BR_WIFI_OP_STA : BR_WIFI_OP_SCAN;
		const uint8_t *ssid = NULL, *psk = NULL;
		int ssid_len = 0, psk_len = 0, r = -1;

		if (op == BR_WIFI_OP_AP) {
			if (plen >= 1 + 32 + 1 && b[12] > 0 && b[12] <= 32) {
				ssid = b + 13;
				ssid_len = b[12];
				psk_len = b[12 + 33];
				psk = b + 12 + 34;
				if (psk_len > 64 || plen < 1 + 32 + 1 + psk_len ||
				    (psk_len && psk_len < 8))
					ssid_len = 0;
			}
			if (!ssid_len)
				op = -1;
		}
		if (op >= 0 && H->wifi_mode)
			r = H->wifi_mode(op, ssid, ssid_len, psk, psk_len);
		H->log("t30: wifi op %d -> %d\n", op, r);
		t30_send(cmd, (uint16_t)(r < 0 ? 0xffff : 0), NULL, 0);
		break;
	}
	case T30_PROBE_PIN: {
		int pin = param & 0xff, lvl = (param >> 8) & 1, r = -1;

		if (probe_pin >= 0 && probe_pin != pin)
			H->probe_pin(probe_pin, 2);	/* previous candidate back */
		probe_pin = -1;
		if (H->probe_pin)
			r = H->probe_pin(pin, lvl);
		if (r >= 0) {
			/* hold the level (also low: the pin's normal function might
			 * drive it high) until the next probe, 0xc5 or the timeout */
			probe_pin = pin;
			probe_until = now + BR_PROBE_MS;
		}
		t30_send(T30_PROBE_PIN, (uint16_t)(r < 0 ? 0xffff : param), NULL, 0);
		break;
	}
	case T30_READY_PIN: {
		int r;

		if (probe_pin >= 0) {
			H->probe_pin(probe_pin, 2);
			probe_pin = -1;
		}
		r = H->set_ready_pin ? H->set_ready_pin(param) : -1;

		H->log("t30: ready line = PA%u -> %d\n", param, r);
		t30_send(T30_READY_PIN, (uint16_t)(r < 0 ? 0xffff : param), NULL, 0);
		break;
	}
	case T30_STATUS:
		send_status();
		break;
	case T30_MCU:
		mcu_passthrough(param, b + BR_HDR_LEN, plen);
		break;
	case T30_GPIO:
		gpio_cmd(b + BR_HDR_LEN, plen);
		break;
	case T30_LED:
		S.led_req = param & BR_LED_BLUE;
		t30_send(T30_LED, S.led_req, NULL, 0);
		break;
	/* requests carry param 0; an old xr871d echoes our reply with param 1:
	 * never answer that (it would ping-pong) */
	case T30_WAKES:
		if (!param)
			wake_hist_send();
		break;
	case T30_POWERLOG:
		if (!param)
			pl_send();
		break;
	case T30_FWD:
		fwd = param & (BR_FWD_LOG | BR_FWD_MCU);
		H->log("t30: forwarding log %s, mcu events %s\n",
		       fwd & BR_FWD_LOG ? "on" : "off", fwd & BR_FWD_MCU ? "on" : "off");
		t30_send(T30_FWD, fwd, NULL, 0);
		break;
	case FWU_CMD_BEGIN:
	case FWU_CMD_DATA:
	case FWU_CMD_VERIFY:
	case FWU_CMD_COMMIT:
	case FWU_CMD_INFO: {
		uint8_t o[32];
		uint16_t olen, r;

		r = fwu_cmd(cmd, param, b + BR_HDR_LEN, plen, o, &olen);
		t30_send(cmd, r, o, olen);
		if (fwu_take_reboot() && H->reboot) {
			H->log("fwu: reboot requested by the T30\n");
			H->reboot();
		}
		break;
	}
	case T30_DBG_OUT:
		if (H->dbg_out)
			H->dbg_out(b + BR_HDR_LEN, plen, param);
		else
			H->log("t30> %.*s\n", plen, (const char *)b + BR_HDR_LEN);
		break;
	case T30_MARKER:
		/* tell xr871d it talks to this firmware, not the stock one */
		t30_send(T30_MARKER, 2, "abus-xr871", 10);
		S.t30_marker_seen = 1;
		H->log("t30: marker \"%.*s\"\n", plen > 32 ? 32 : plen,
		       (const char *)b + BR_HDR_LEN);
		break;
	default:
		H->log("t30: cmd 0x%02x param %u len %u\n", cmd, param, plen);
		break;
	}
}

/* CRC-16/CCITT-FALSE over header bytes 4..7 and 10.. (len, cmd, flag,
 * param, payload). Frames from our xr871d carry it in bytes 8..9 with flag
 * byte 7 = 0x02 (the vendor value is 0x01, bytes 8..9 zero). */
static uint16_t frame_crc(const uint8_t *f, int plen)
{
	uint16_t crc = 0xffff;
	int i, j;

	for (i = 4; i < BR_HDR_LEN + plen; i++) {
		if (i == 8 || i == 9)
			continue;
		crc ^= (uint16_t)f[i] << 8;
		for (j = 0; j < 8; j++)
			crc = crc & 0x8000 ? (uint16_t)(crc << 1) ^ 0x1021 : (uint16_t)(crc << 1);
	}
	return crc;
}

/*
 * Plain text from the T30 outside of frames (a boot loader or kernel that
 * prints on UART0, the link UART) goes to the log as "t30 tx: ..." lines, for
 * the first BR_T30_TEXT_MS after the T30 is powered on. Frames are never
 * affected; non-printable bytes are dropped.
 */
#define BR_T30_TEXT_MS	30000
#define BR_T30_TEXT_MAX	120
static char t30_txt[BR_T30_TEXT_MAX + 1];
static int t30_txt_n;

static void t30_text_flush(void)
{
	if (t30_txt_n) {
		t30_txt[t30_txt_n] = 0;
		H->log("t30 tx: %s\n", t30_txt);
		t30_txt_n = 0;
	}
}

static void t30_text_byte(uint8_t c)
{
	if (c == '\n' || c == '\r') {
		t30_text_flush();
		return;
	}
	if (c < 0x20 || c > 0x7e)
		return;
	t30_txt[t30_txt_n++] = (char)c;
	if (t30_txt_n >= BR_T30_TEXT_MAX)
		t30_text_flush();
}

void bridge_t30_rx(const uint8_t *in, int n)
{
	static uint8_t buf[BR_HDR_LEN + BR_MAX_PAYLOAD];
	/* bytes to parse again after a damaged CRC frame (no recursion: the
	 * thread stack is small); replay data comes before the rest of in[] */
	static uint8_t replay[2 * sizeof(buf)], tmp[2 * sizeof(buf)];
	static int rp, rn;
	static uint32_t acc, last_ms;
	uint32_t now = H->millis();
	int i = 0;

	/* a frame arrives in one burst at 115200 baud (<= 23 ms); a gap
	 * means bytes were lost: drop the partial frame, but hunt through its
	 * bytes again - the next frame may have been read into it. The glue
	 * calls this with n == 0 while idle so the gap is noticed in time. */
	if (rx_have >= 0 && now - last_ms > 200) {
		if (rx_have > 4 && rp == rn) {
			S.t30_bad++;
			memcpy(replay, buf + 4, rx_have - 4);
			rp = 0;
			rn = rx_have - 4;
			acc = 0;
		}
		rx_have = -1;
	}
	if (n > 0 || rp < rn)
		last_ms = now;
	for (;;) {
		uint8_t c;

		int fresh = 0;

		if (rp < rn)
			c = replay[rp++];
		else if (i < n) {
			c = in[i++];
			fresh = 1;
		} else
			break;
		acc = (acc >> 8) | ((uint32_t)c << 24);
		if (fresh && rx_have < 0 && S.t30_on &&
		    now - S.t30_power_on_ms < BR_T30_TEXT_MS)
			t30_text_byte(c);
		/* the magic restarts a frame, except inside the payload of a
		 * CRC frame: binary payloads (firmware update data) may contain
		 * aa 55 aa 55, and a damaged CRC frame is caught by the CRC.
		 * Vendor-style frames (no CRC) resync as before. */
		if (acc == 0x55aa55aaU &&
		    (rx_have < BR_HDR_LEN || buf[7] != BR_FLAG_CRC)) {
			buf[0] = 0xaa; buf[1] = 0x55; buf[2] = 0xaa; buf[3] = 0x55;
			/* the two 0x55 of the magic were taken as text 'U' */
			if (rx_have < 0) {
				int k;

				for (k = 0; k < 2 && t30_txt_n &&
				     t30_txt[t30_txt_n - 1] == 'U'; k++)
					t30_txt_n--;
				t30_text_flush();
			}
			rx_have = 4;
			continue;
		}
		if (rx_have < 0)
			continue;
		buf[rx_have++] = c;
		if (rx_have >= 6) {
			uint16_t plen = buf[4] | (buf[5] << 8);

			if (plen > BR_MAX_PAYLOAD) {
				S.t30_bad++;
				rx_have = -1;
			} else if (rx_have == BR_HDR_LEN + plen) {
				if (buf[7] == BR_FLAG_CRC &&
				    frame_crc(buf, plen) != (uint16_t)(buf[8] | buf[9] << 8)) {
					/* damaged on the line (lost bytes): drop it;
					 * the next frame may have been read into it
					 * (also just its first bytes), so hunt through
					 * everything after the magic again */
					int m = rx_have, t = m - 4;

					S.t30_bad++;
					rx_have = -1;
					memcpy(tmp, buf + 4, t);
					memcpy(tmp + t, replay + rp, rn - rp);
					t += rn - rp;
					memcpy(replay, tmp, t);
					rp = 0;
					rn = t;
					acc = 0;
				} else {
					t30_handle(buf, rx_have);
					rx_have = -1;
				}
			}
		}
	}
}

/* ---- MCU side --------------------------------------------------------- */

static void mcu_send(uint8_t cmd, uint8_t val)
{
	if (H->mcu_send(cmd, val) == 0)
		S.mcu_tx++;
	else {
		S.mcu_tx_err++;
		H->log("mcu: send {0x%02x,0x%02x} failed\n", cmd, val);
	}
}

void bridge_mcu_rx(uint8_t cmd, uint8_t val)
{
	S.mcu_rx++;
	switch (cmd) {
	case 0x00:
		return;			/* empty read */
	case MCU_HEARTBEAT:
		S.mcu_hb++;
		mcu_send(MCU_HEARTBEAT, val);
		mcu_forward(cmd, val);
		return;
	case MCU_Q_VERSION:
		S.mcu_version = val;
		H->log("mcu: software version %u\n", val);
		mcu_forward(cmd, val);
		return;
	case MCU_Q_STATE1:
	case MCU_Q_STATE2:
		if (cmd == MCU_Q_STATE1) {
			/* answer to the boot query {0x1e}: USB state (0 = no
			 * USB), the same meaning as event 0x0c (stock
			 * FUN_00013d6c) - known at boot, not only after the
			 * first plug change */
			usb_set(val);
			S.mcu_usb = val;
			S.mcu_state1 = val;
			S.mcu_seen |= 1 | 4;
		} else {
			S.mcu_state2 = val;
			S.mcu_seen |= 2;
		}
		H->log("mcu: state 0x%02x = 0x%02x\n", cmd, val);
		mcu_forward(cmd, val);
		return;
	default:
		if (cmd == MCU_EV_USB) {
			S.mcu_usb = val;
			S.mcu_seen |= 4;
		} else if (cmd == MCU_EV_MAINBAT) {
			S.mcu_mainbat = val;
			S.mcu_seen |= 8;
		}
		mcu_forward(cmd, val);
		/* events: 0x0d PIR, 0x12/0x13 keys, 0x0c USB, 0x2d battery,
		 * 0x08 tamper ... - acknowledged like the stock firmware */
		H->log("mcu: event 0x%02x val 0x%02x\n", cmd, val);
		/* a wake first: every MCU write costs a 22 ms MCU wake-up, so
		 * the DSP rail request of bridge_wake() goes out before the
		 * acknowledge (PIR event -> T30 power-on 22 ms earlier) */
		if (cmd == MCU_EV_PIR) {
			/* tell a running T30 (night light); a sleeping one is woken
			 * with wake source 0x101 and handles that itself */
			if (st == ST_ON && !reset_until)
				t30_send(XR_PIR, val, NULL, 0);
			bridge_wake(BR_WAKE_PIR);
		}
		else if (cmd == MCU_EV_KEY1 || cmd == MCU_EV_KEY2 ||
			 cmd == MCU_EV_KEYPRESS)
			/* 0x06 = short press (stock DOOR_KEY wakes the T30;
			 * 2026-11-26 camera 3: arrives without a reboot) */
			bridge_wake(BR_WAKE_KEY);
		mcu_send(MCU_HEARTBEAT, val);
		if (cmd == MCU_EV_USB)
			usb_set(val);
		return;
	}
}

/* USB state from the MCU: a power log record on every change, including
 * the first answer after boot (shows whether a cold boot came with USB) */
static void usb_set(uint8_t val)
{
	int u = val ? 1 : 0;

	if (S.usb == u)
		return;
	S.usb = u;
	pl_write(BR_PL_T_USB);
}

/* ---- lifecycle -------------------------------------------------------- */

void bridge_reset_info(uint8_t cause, uint8_t fault, uint16_t boots)
{
	rst_cause = cause;
	rst_fault = fault;
	rst_boots = boots;
}

void bridge_battery(int soc, int mv, int t2e, int t2f)
{
	if (soc < 0 || soc > 100)
		return;
	S.t2e = t2e;
	S.t2f = t2f;
	if (S.usb == 1 && S.bat_soc == 100 && soc < 100) {
		H->log("bat: %d%% on USB after full: charge restart {0x21}\n", soc);
		mcu_send(MCU_CHARGE, 0);
		mcu_send(MCU_CHARGE, 1);
		S.chg_restarts++;
	}
	S.bat_soc = soc;
	S.bat_mv = mv;
	if (S.usb == 1)
		pl_snap = 0xff;		/* re-armed by USB power */
	else if (S.usb == 0 && soc <= BR_PL_SNAP_SOC && soc < pl_snap) {
		pl_snap = (uint8_t)soc;
		pl_write(BR_PL_T_LOW);
	}
	if (S.usb == 0 && soc < BR_LOWBAT_SOC && mv > 0 && mv < BR_LOWBAT_MAX_MV) {
		if (S.lowbat_n != 0xff && ++S.lowbat_n >= BR_LOWBAT_READS) {
			H->log("bat: %d%% %d mV without USB: low power shutdown {0x24}\n", soc, mv);
			pl_write(BR_PL_T_SHUTDOWN);
			mcu_send(MCU_LOW_POWER, 0);
			S.lowbat_n = 0xff;
		}
	} else if (S.usb == 1 || S.lowbat_n != 0xff) {
		S.lowbat_n = 0;
	}
}

void bridge_init(const struct bridge_hal *hal, uint32_t wake_source)
{
	H = hal;
	memset(&S, 0, sizeof(S));
	S.usb = -1;
	S.bat_soc = S.bat_mv = S.t2e = S.t2f = -1;
	wake_src = wake_source;
	dhcp_reset();
	fwu_init(hal);
	H->log("abus-xr871 keepalive firmware, milestone 1 (%s%s%s)\n", CORE_VERSION,
	       H->version ? ", " : "", H->version ? H->version : "");
	S.last_wake = wake_source;	/* also in the boot record */
	pl_init();
	if (wake_source == BR_WAKE_COLD)
		pl_write(BR_PL_T_BOOT);

	mcu_send(MCU_Q_STATE1, 0);
	mcu_send(MCU_Q_STATE2, 0);
	mcu_send(MCU_Q_VERSION, 0);

	H->t30_power(1);
	S.t30_power_on_ms = H->millis();
	boot_hello = S.t30_hello;
	S.t30_on = 1;
	S.last_wake = wake_source;
	st = ST_ON;
	mcu_send(MCU_DSP_POWER, 0x07);
	H->log("t30: powered on\n");
	last_status_ms = S.t30_power_on_ms;
}

static void t30_off(void)
{
	gpio_release();
	S.led_req = 0;
	H->t30_power(0);
	mcu_send(MCU_DSP_POWER, 0x09);
	reset_until = 0;
	rail_wait = 0;
	st = ST_OFF;
	fwd = 0;
	S.t30_on = 0;
	S.sleeps++;
	wq_clear();
	H->log("t30: powered off (sleep #%lu)\n", (unsigned long)S.sleeps);
	if (pending_wake) {
		/* an event arrived during the grace time: clean reboot */
		wake_at = H->millis() + 500;
		if (!wake_at)
			wake_at = 1;
	} else if (H->low_power) {
		H->low_power(1);
	}
}

void bridge_wake(uint32_t reason)
{
	if (st == ST_ON)
		return;
	if (st == ST_GRACE) {
		if (!pending_wake)
			pending_wake = reason;
		return;
	}
	if (H->low_power)
		H->low_power(0);
	if (pending_wake) {
		reason = pending_wake;
		pending_wake = 0;
	}
	wake_at = 0;
	wake_src = reason;
	{
		unsigned i = wh_count++ % BR_WAKE_HIST;

		wh[i].ms = H->millis();
		wh[i].reason = (uint16_t)reason;
		wh[i].port = wake_port;
		memcpy(wh[i].ip, wake_ip, 4);
		wake_port = 0;
		memset(wake_ip, 0, 4);
	}
	fwd = 0;
	S.wakes++;
	S.last_wake = reason;
	S.t30_hb = 0;
	S.t30_on = 1;
	st = ST_ON;
	/* 2026-11-26 camera 3: GPIO high together with {0x05,0x07} left the
	 * T30 dead after a standby (no SPI frame until the 180 s stall reset,
	 * whose 3 s off/on always booted it). Ask the MCU for the DSP rail
	 * first, keep the T30 off and power it from bridge_poll later. */
	mcu_send(MCU_DSP_POWER, 0x07);
	H->t30_power(0);
	rail_wait = 1;
	reset_until = H->millis() + wake_rail_ms;
	if (!reset_until)
		reset_until = 1;
	H->log("t30: woken, reason 0x%03lx, power on in %u ms\n",
	       (unsigned long)reason, (unsigned)wake_rail_ms);
}

void bridge_wake_rail(uint32_t ms)
{
	wake_rail_ms = ms > BR_WAKE_RAIL_MAX_MS ? BR_WAKE_RAIL_MAX_MS : ms;
	H->log("t30: wake rail wait %lu ms\n", (unsigned long)wake_rail_ms);
}

void bridge_t30_auto(int on)
{
	auto_reset = on;
	H->log("t30: automatic reset %s\n", on ? "on" : "off");
}

static void t30_cycle(const char *why, uint32_t off_ms)
{
	uint32_t now = H->millis();

	if (st != ST_ON || reset_until)
		return;
	H->log("t30: power-cycle (%s), off %lu ms\n", why, (unsigned long)off_ms);
	H->t30_power(0);
	reset_until = now + off_ms;
	if (!reset_until)
		reset_until = 1;
	last_reset_ms = now;
	S.t30_resets++;
	wq_clear();
}

void bridge_t30_reset(const char *why)
{
	t30_cycle(why, BR_RESET_OFF_MS);
}

/* boot retries keep the T30 off longer each time: a quick re-power did not
 * reset it on camera 3 (2026-11-26), one after ~6 min off always did */
static const uint32_t boot_off_ms[BR_BOOT_RETRIES] = BR_BOOT_OFF_MS;

/* T30 on and past boot, but no SPI traffic or no heartbeat for too long */
static void t30_watch(uint32_t now)
{
	if (st != ST_ON || reset_until) {
		stall_ref_ms = now;
		stall_frames = S.spi_frames;
		return;
	}
	if (S.spi_frames != stall_frames) {
		stall_frames = S.spi_frames;
		stall_ref_ms = now;
	}
	if (!auto_reset)
		return;
	/* no hello after a power-on: the T30 did not boot; retry quickly and
	 * outside the holdoff, a few times (a T30 without xr871d never says
	 * hello, so give up after BR_BOOT_RETRIES and leave it to the stall
	 * check below) */
	if (S.t30_hello == boot_hello && boot_retries < BR_BOOT_RETRIES &&
	    now - S.t30_power_on_ms >= BR_BOOT_MS) {
		last_reset_ms = 0;
		t30_cycle("no hello after power-on", boot_off_ms[boot_retries]);
		boot_retries++;
		return;
	}
	if (now - S.t30_power_on_ms < BR_STALL_MS)
		return;
	if (last_reset_ms && now - last_reset_ms < BR_RESET_HOLDOFF_MS)
		return;
	if (now - stall_ref_ms >= BR_STALL_MS)
		bridge_t30_reset("no SPI frames");
	else if (S.t30_hb && now - S.t30_last_hb_ms >= BR_STALL_MS)
		bridge_t30_reset("no heartbeat");
	else if (!S.t30_hb && S.t30_frames == 0)
		bridge_t30_reset("T30 never talked");
}

uint32_t bridge_poll_wait(uint32_t max_ms)
{
	int32_t left;

	if (!reset_until)
		return max_ms;
	left = (int32_t)(reset_until - H->millis());
	if (left <= 0)
		return 1;
	return (uint32_t)left < max_ms ? (uint32_t)left : max_ms;
}

void bridge_poll(void)
{
	uint32_t now = H->millis();

	mono_ms();		/* keeps the 64-bit clock across the millis() wrap */
	if (reset_until && (int32_t)(now - reset_until) >= 0) {
		reset_until = 0;
		S.t30_hb = 0;
		S.t30_power_on_ms = now;
		boot_hello = S.t30_hello;
		H->t30_power(1);
		H->log(rail_wait ? "t30: powered on (wake)\n" :
		       "t30: powered on again after reset\n");
		rail_wait = 0;
	}
	t30_watch(now);

	if (probe_pin >= 0 && (int32_t)(now - probe_until) >= 0) {
		H->probe_pin(probe_pin, 2);	/* safety: release, never leave a pin high */
		probe_pin = -1;
	}
	if (st == ST_GRACE && (int32_t)(now - grace_until) >= 0)
		t30_off();
	if (st == ST_OFF && wake_at && (int32_t)(now - wake_at) >= 0)
		bridge_wake(BR_WAKE_TIMER);
	dhcp_poll(now);
	gpio_poll(now);
	log_drain(now);
	if (now - last_status_ms < (st == ST_OFF ? 60000u : 10000u))
		return;
	last_status_ms = now;
	H->log("status: t30 frames %lu hb %lu (last %lu ms ago) hello %lu bad %lu marker %d | "
	       "mcu rx %lu tx %lu err %lu hb %lu ver %u\n",
	       (unsigned long)S.t30_frames, (unsigned long)S.t30_hb,
	       (unsigned long)(S.t30_hb ? now - S.t30_last_hb_ms : 0),
	       (unsigned long)S.t30_hello, (unsigned long)S.t30_bad, S.t30_marker_seen,
	       (unsigned long)S.mcu_rx, (unsigned long)S.mcu_tx,
	       (unsigned long)S.mcu_tx_err, (unsigned long)S.mcu_hb, S.mcu_version);
	H->log("status: spi frames %lu bad %lu eth up %lu down %lu wifi-drop %lu resend %lu\n",
	       (unsigned long)S.spi_frames, (unsigned long)S.spi_bad,
	       (unsigned long)S.spi_eth_up, (unsigned long)S.spi_eth_down,
	       (unsigned long)S.wifi_drop, (unsigned long)S.spi_resend);
	if (st == ST_ON && S.t30_hb && now - S.t30_last_hb_ms > 6000)
		H->log("WARN: no T30 heartbeat for %lu ms (stock would power-cycle; we don't)\n",
		       (unsigned long)(now - S.t30_last_hb_ms));
}

/* ---- SPI data path ---------------------------------------------------- */

#define WQ_LEN 24	/* 8 tail-dropped ~2 % of a download (cam4 2026-12-19) */
static uint8_t wq[WQ_LEN][SPIF_MAX_PAYLOAD];
static uint16_t wq_len[WQ_LEN];
static unsigned wq_head, wq_count;
static uint16_t spi_seq;

/* SPIF_CAP_SHORT: queued frames in the armed transfer, popped only when the
 * T30 clocked enough bytes to carry them (else they go out again) */
static int infl_k, infl_bytes;
static uint8_t spi_caps;	/* SPIF_CAP_* of this port, see bridge_spi_set_caps */

static void wq_clear(void)
{
	wq_head = wq_count = 0;
	infl_k = 0;
}

static void wq_pop(int k)
{
	wq_head = (wq_head + k) % WQ_LEN;
	wq_count -= k;
	S.spi_eth_down += k;
}

void bridge_spi_set_caps(uint8_t caps)
{
	spi_caps = caps;
}

/* Wake-on-LAN magic packet: 6 x 0xff followed by 16 x the target MAC,
 * anywhere in the frame (UDP port 9/7 or raw ethertype 0x0842) */
static int is_magic(const uint8_t *p, int len)
{
	int i, j, k;

	if (!t30_mac_known)
		return 0;
	for (i = 0; i + 102 <= len; i++) {
		for (j = 0; j < 6 && p[i + j] == 0xff; j++)
			;
		if (j < 6)
			continue;
		for (k = 0; k < 16; k++)
			if (memcmp(p + i + 6 + k * 6, t30_mac, 6))
				break;
		if (k == 16)
			return 1;
	}
	return 0;
}

/* ---- standby DHCP renewal (see BR_DHCP_* in bridge_core.h) ------------- */

static struct {
	uint8_t cid[34], cid_len;	/* option 61 of the T30's requests */
	uint8_t host[34], host_len;	/* option 12 */
	uint8_t ip[4], srv_ip[4], srv_mac[6];
	uint32_t lease_s, t1_s;		/* from the last ACK */
	uint32_t ack_ms;		/* when that ACK was seen */
	uint32_t next_ms;		/* next standby request (0 = none due) */
	uint32_t xid;
	int valid;			/* a lease is known and not given up */
} dh;

static void dhcp_reset(void)
{
	memset(&dh, 0, sizeof(dh));
}

static uint32_t get_be32(const uint8_t *p)
{
	return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

/* IPv4/UDP frame between DHCP ports: returns the BOOTP offset, else 0 */
static int dhcp_off(const uint8_t *eth, int len, unsigned sport, unsigned dport)
{
	unsigned ihl;
	int b;

	if (len < 14 + 20 + 8 + 240 || eth[12] != 0x08 || eth[13] != 0x00 ||
	    (eth[14] >> 4) != 4 || eth[23] != 17)
		return 0;
	if ((eth[20] & 0x3f) || eth[21])	/* fragments: not ours */
		return 0;
	ihl = (eth[14] & 0x0f) * 4;
	b = 14 + ihl;
	if (ihl < 20 || len < b + 8 + 240)
		return 0;
	if ((unsigned)(eth[b] << 8 | eth[b + 1]) != sport ||
	    (unsigned)(eth[b + 2] << 8 | eth[b + 3]) != dport)
		return 0;
	b += 8;
	if (get_be32(eth + b + 236) != 0x63825363)	/* magic cookie */
		return 0;
	return b;
}

/* find option code in the BOOTP options; returns its length or -1 */
static int dhcp_opt(const uint8_t *eth, int len, int b, uint8_t code, const uint8_t **val)
{
	int i = b + 240;

	while (i < len) {
		uint8_t c = eth[i];

		if (c == 255)
			break;
		if (c == 0) {
			i++;
			continue;
		}
		if (i + 1 >= len || i + 2 + eth[i + 1] > len)
			break;
		if (c == code) {
			*val = eth + i + 2;
			return eth[i + 1];
		}
		i += 2 + eth[i + 1];
	}
	return -1;
}

/* T30 -> LAN: remember client id and hostname of its requests */
static void dhcp_learn_up(const uint8_t *eth, int len)
{
	const uint8_t *v;
	int b = dhcp_off(eth, len, 68, 67), n;

	if (!b || eth[b] != 1)
		return;
	n = dhcp_opt(eth, len, b, 61, &v);
	if (n > 0 && n <= (int)sizeof(dh.cid)) {
		memcpy(dh.cid, v, n);
		dh.cid_len = n;
	}
	n = dhcp_opt(eth, len, b, 12, &v);
	if (n > 0 && n <= (int)sizeof(dh.host)) {
		memcpy(dh.host, v, n);
		dh.host_len = n;
	}
}

/* LAN -> T30 (or to us in standby): ACK / NAK for the T30's MAC.
 * Returns 1 when the frame was a DHCP reply for the T30. */
static int dhcp_learn_down(const uint8_t *eth, int len)
{
	const uint8_t *v;
	int b = dhcp_off(eth, len, 67, 68);
	uint8_t type;
	uint32_t lease, t1;

	if (!b || eth[b] != 2 || !t30_mac_known || memcmp(eth + b + 28, t30_mac, 6))
		return 0;
	if (dhcp_opt(eth, len, b, 53, &v) != 1)
		return 1;
	type = v[0];
	if (st == ST_OFF && get_be32(eth + b + 4) != dh.xid)
		return 1;		/* not the answer to our request */
	if (type == 6) {		/* NAK */
		if (st == ST_OFF) {
			S.dhcp_nak++;
			H->log("dhcp: NAK, lease given up until the T30 asks again\n");
		}
		dh.valid = 0;
		dh.next_ms = 0;
		return 1;
	}
	if (type != 5)			/* only ACKs carry the lease */
		return 1;
	if (dhcp_opt(eth, len, b, 51, &v) != 4 || dhcp_opt(eth, len, b, 54, &v) < 0)
		return 1;
	dhcp_opt(eth, len, b, 51, &v);
	lease = get_be32(v);
	dhcp_opt(eth, len, b, 54, &v);
	memcpy(dh.srv_ip, v, 4);
	t1 = lease / 2;
	if (dhcp_opt(eth, len, b, 58, &v) == 4 && get_be32(v) && get_be32(v) < lease)
		t1 = get_be32(v);
	if (t1 > BR_DHCP_MAX_T1_S)
		t1 = BR_DHCP_MAX_T1_S;
	if (lease < 60 || t1 < 30)	/* nonsense: ignore */
		return 1;
	if (lease > 1700000u)		/* keep lease_s * 1000 in 32 bit */
		lease = 1700000u;
	memcpy(dh.ip, eth + b + 16, 4);	/* yiaddr */
	memcpy(dh.srv_mac, eth + 6, 6);
	dh.lease_s = lease;
	dh.t1_s = t1;
	dh.ack_ms = H->millis();
	dh.valid = 1;
	dh.next_ms = 0;
	if (!t30_ip_known || memcmp(t30_ip, dh.ip, 4)) {
		memcpy(t30_ip, dh.ip, 4);
		t30_ip_known = 1;
	}
	if (st == ST_OFF) {
		S.dhcp_ack++;
		H->log("dhcp: renewed %u.%u.%u.%u for %lu s\n", dh.ip[0], dh.ip[1],
		       dh.ip[2], dh.ip[3], (unsigned long)lease);
	}
	return 1;
}

static uint16_t ip_csum(const uint8_t *p, int n)
{
	uint32_t s = 0;
	int i;

	for (i = 0; i + 1 < n; i += 2)
		s += p[i] << 8 | p[i + 1];
	while (s >> 16)
		s = (s & 0xffff) + (s >> 16);
	return (uint16_t)~s;
}

/* build a RENEWING DHCPREQUEST (unicast to the server); returns its length */
int bridge_dhcp_build(uint8_t *f, int cap)
{
	int o, b = 14 + 20 + 8, ulen, iplen;
	uint16_t c;

	if (!dh.valid || !t30_mac_known || cap < b + 300 + 80)
		return 0;
	memset(f, 0, b + 240);
	memcpy(f, dh.srv_mac, 6);
	memcpy(f + 6, t30_mac, 6);
	f[12] = 0x08;
	/* BOOTP */
	f[b] = 1;
	f[b + 1] = 1;
	f[b + 2] = 6;
	f[b + 4] = dh.xid >> 24; f[b + 5] = dh.xid >> 16; f[b + 6] = dh.xid >> 8; f[b + 7] = dh.xid;
	memcpy(f + b + 12, dh.ip, 4);		/* ciaddr */
	memcpy(f + b + 28, t30_mac, 6);	/* chaddr */
	f[b + 236] = 0x63; f[b + 237] = 0x82; f[b + 238] = 0x53; f[b + 239] = 0x63;
	o = b + 240;
	f[o++] = 53; f[o++] = 1; f[o++] = 3;	/* DHCPREQUEST */
	if (dh.cid_len) {
		f[o++] = 61; f[o++] = dh.cid_len;
		memcpy(f + o, dh.cid, dh.cid_len);
		o += dh.cid_len;
	}
	if (dh.host_len) {
		f[o++] = 12; f[o++] = dh.host_len;
		memcpy(f + o, dh.host, dh.host_len);
		o += dh.host_len;
	}
	f[o++] = 55; f[o++] = 4; f[o++] = 1; f[o++] = 3; f[o++] = 6; f[o++] = 51;
	f[o++] = 255;
	while (o < b + 300)			/* BOOTP minimum size */
		f[o++] = 0;
	ulen = o - (14 + 20);
	iplen = o - 14;
	/* IPv4 */
	f[14] = 0x45;
	f[16] = iplen >> 8; f[17] = iplen;
	f[22] = 64;
	f[23] = 17;
	memcpy(f + 26, dh.ip, 4);
	memcpy(f + 30, dh.srv_ip, 4);
	c = ip_csum(f + 14, 20);
	f[24] = c >> 8; f[25] = c;
	/* UDP 68 -> 67, checksum 0 (allowed for IPv4) */
	f[34] = 0; f[35] = 68; f[36] = 0; f[37] = 67;
	f[38] = ulen >> 8; f[39] = ulen;
	return o;
}

static void dhcp_poll(uint32_t now)
{
	uint8_t f[14 + 20 + 8 + 300 + 80];
	uint32_t age, n;

	if (st != ST_OFF || !dh.valid || !H->wifi_tx_async)
		return;
	age = now - dh.ack_ms;
	if (age >= dh.lease_s * 1000u) {
		H->log("dhcp: lease ran out without an answer, giving up\n");
		dh.valid = 0;
		return;
	}
	if (age < dh.t1_s * 1000u)
		return;
	if (dh.next_ms && (int32_t)(now - dh.next_ms) < 0)
		return;
	dh.xid = (dh.xid * 1103515245u + 12345u) ^ now ^ get_be32(t30_mac + 2);
	n = bridge_dhcp_build(f, sizeof(f));
	if (!n)
		return;
	H->wifi_tx_async(f, n);	/* never block under the core lock */
	S.dhcp_req++;
	dh.next_ms = now + BR_DHCP_RETRY_MS;
	if (!dh.next_ms)
		dh.next_ms = 1;
	H->log("dhcp: renewing %u.%u.%u.%u (T30 asleep, lease age %lu s)\n",
	       dh.ip[0], dh.ip[1], dh.ip[2], dh.ip[3], (unsigned long)(age / 1000));
}

/* at hello: only the newest few (the full list: 0xd6, 'xr871d -c wakes') */
#define BR_WAKE_HIST_LOG 4
static void wake_hist_log(uint32_t now)
{
	unsigned n = wh_count < BR_WAKE_HIST_LOG ? wh_count : BR_WAKE_HIST_LOG, k;

	for (k = 0; k < n; k++) {
		unsigned i = (wh_count - 1 - k) % BR_WAKE_HIST;

		if (wh[i].port)
			H->log("t30: wake #%u -%lus reason 0x%03x port %u from %u.%u.%u.%u\n",
			       wh_count - k, (unsigned long)((now - wh[i].ms) / 1000),
			       wh[i].reason, wh[i].port, wh[i].ip[0], wh[i].ip[1],
			       wh[i].ip[2], wh[i].ip[3]);
		else
			H->log("t30: wake #%u -%lus reason 0x%03x\n", wh_count - k,
			       (unsigned long)((now - wh[i].ms) / 1000), wh[i].reason);
	}
}

/* 0xd6 reply: the wake history, newest first (see bridge_core.h) */
static void wake_hist_send(void)
{
	uint8_t p[4 + 12 * BR_WAKE_HIST], *q = p + 4;
	unsigned n = wh_count < BR_WAKE_HIST ? wh_count : BR_WAKE_HIST, k;
	uint32_t now = H->millis();

	put_le32(p, wh_count);
	for (k = 0; k < n; k++, q += 12) {
		unsigned i = (wh_count - 1 - k) % BR_WAKE_HIST;

		put_le32(q, now - wh[i].ms);
		q[4] = wh[i].reason; q[5] = wh[i].reason >> 8;
		q[6] = wh[i].port; q[7] = wh[i].port >> 8;
		memcpy(q + 8, wh[i].ip, 4);
	}
	t30_send(T30_WAKES, n, p, (uint16_t)(q - p));
}

/* ---- power log (flash ring, survives the power cut; bridge_core.h) ---- */


static uint16_t pl_sum(const uint8_t *r)
{
	uint16_t s = 0x5a5a;
	int i;

	for (i = 0; i < 30; i++)
		s = (uint16_t)((s << 1 | s >> 15) ^ r[i]);
	return s;
}

static int pl_valid(const uint8_t *r)
{
	return (r[0] | r[1] << 8 | r[2] << 16 | (uint32_t)r[3] << 24) == BR_PL_MAGIC &&
	       (r[30] | r[31] << 8) == pl_sum(r);
}

static int pl_erased(const uint8_t *r)
{
	int i;

	for (i = 0; i < BR_PL_REC; i++)
		if (r[i] != 0xff)
			return 0;
	return 1;
}

static void pl_init(void)
{
	uint8_t r[BR_PL_REC];
	uint32_t best = 0;
	int i, found = -1;

	pl_next = -1;
	pl_snap = 0xff;
	if (!H->flash_read || !H->flash_write || !H->flash_erase4k)
		return;
	for (i = 0; i < BR_PL_SLOTS; i++) {
		uint32_t q;

		if (H->flash_read(BR_PL_BASE + i * BR_PL_REC, r, BR_PL_REC))
			return;
		if (!pl_valid(r))
			continue;
		q = r[4] | r[5] << 8 | r[6] << 16 | (uint32_t)r[7] << 24;
		if (found < 0 || q > best)
			best = q, found = i;
	}
	pl_seq = found < 0 ? 1 : best + 1;
	pl_next = found < 0 ? 0 : (found + 1) % BR_PL_SLOTS;
	if (found >= 0 && !H->flash_read(BR_PL_BASE + found * BR_PL_REC, r, BR_PL_REC))
		H->log("power: last record #%lu type %u, %u%% %u mV, up %lu s, usb %u\n",
		       (unsigned long)best, r[8], r[9], r[10] | r[11] << 8,
		       (unsigned long)(r[12] | r[13] << 8 | r[14] << 16 | (uint32_t)r[15] << 24),
		       r[24]);
}

static void pl_write(uint8_t type)
{
	uint8_t r[BR_PL_REC], cur[BR_PL_REC];
	uint32_t up = H->millis() / 1000;
	int tries;

	if (pl_next < 0)
		return;
	/* next slot: erase a sector when entering it, skip damaged slots */
	for (tries = 0; tries < BR_PL_SLOTS; tries++) {
		uint32_t a = BR_PL_BASE + pl_next * BR_PL_REC;

		if (H->flash_read(a, cur, BR_PL_REC))
			return;
		if (pl_erased(cur))
			break;
		if (!(a & 0xfff)) {
			if (H->flash_erase4k(a))
				return;
			break;
		}
		pl_next = (pl_next + 1) % BR_PL_SLOTS;
	}
	memset(r, 0, sizeof(r));
	put_le32(r, BR_PL_MAGIC);
	put_le32(r + 4, pl_seq);
	r[8] = type;
	r[9] = S.bat_soc >= 0 && S.bat_soc <= 100 ? (uint8_t)S.bat_soc : 0xff;
	r[10] = S.bat_mv > 0 ? S.bat_mv & 0xff : 0;
	r[11] = S.bat_mv > 0 ? (S.bat_mv >> 8) & 0xff : 0;
	put_le32(r + 12, up);
	if (type == BR_PL_T_BOOT) {
		r[16] = rst_cause;
		r[17] = rst_fault;
		r[18] = rst_boots & 0xff;
		r[19] = rst_boots >> 8;
	} else {
		put_le32(r + 16, S.wakes);
		put_le32(r + 20, S.sleeps);
	}
	r[24] = S.usb < 0 ? 0xff : (uint8_t)S.usb;
	r[25] = S.lowbat_n;
	r[26] = S.t2e >= 0 ? S.t2e & 0xff : 0xff;
	r[27] = S.t2e >= 0 ? (S.t2e >> 8) & 0xff : 0xff;
	r[28] = S.last_wake & 0xff;
	r[29] = (S.last_wake >> 8) & 0xff;
	r[30] = pl_sum(r) & 0xff;
	r[31] = pl_sum(r) >> 8;
	if (H->flash_write(BR_PL_BASE + pl_next * BR_PL_REC, r, BR_PL_REC))
		return;
	S.pl_writes++;
	pl_seq++;
	pl_next = (pl_next + 1) % BR_PL_SLOTS;
}

/* 0xd7 reply: the newest records (see bridge_core.h) */
static void pl_send(void)
{
	uint8_t p[7 * BR_PL_REC];
	int n = 0, k, i;

	for (k = 1; pl_next >= 0 && k <= BR_PL_SLOTS && n < 7; k++) {
		i = (pl_next - k + BR_PL_SLOTS) % BR_PL_SLOTS;
		if (H->flash_read(BR_PL_BASE + i * BR_PL_REC, p + n * BR_PL_REC, BR_PL_REC))
			break;
		if (pl_valid(p + n * BR_PL_REC))
			n++;
		else if (!pl_erased(p + n * BR_PL_REC))
			continue;
		else if (k > 1)
			break;		/* older part of the ring is empty */
	}
	t30_send(T30_POWERLOG, n, p, (uint16_t)(n * BR_PL_REC));
}

/* ICMP echo for the T30's IP while it sleeps: monitoring by ping must not
 * wake it (each wake boots the T30). Reply from the T30's MAC and IP. */
static void standby_icmp_reply(const uint8_t *req, int len)
{
	static uint8_t r[BR_ICMP_MAX];
	unsigned ihl = (req[14] & 0x0f) * 4, tot = req[16] << 8 | req[17];
	uint32_t s;
	int i, il;

	if (tot < ihl + 8 || 14 + (int)tot > len || 14 + (int)tot > (int)sizeof(r))
		return;
	memcpy(r, req, 14 + tot);
	memcpy(r, req + 6, 6);		/* back to the sender's MAC */
	memcpy(r + 6, t30_mac, 6);
	memcpy(r + 26, req + 30, 4);	/* src = T30 */
	memcpy(r + 30, req + 26, 4);
	r[22] = 64;			/* TTL */
	r[24] = r[25] = 0;
	for (s = 0, i = 0; i < (int)ihl; i += 2)
		s += r[14 + i] << 8 | r[14 + i + 1];
	while (s >> 16)
		s = (s & 0xffff) + (s >> 16);
	s = ~s & 0xffff;
	r[24] = s >> 8; r[25] = s & 0xff;
	il = tot - ihl;
	r[14 + ihl] = 0;		/* echo reply */
	r[14 + ihl + 2] = r[14 + ihl + 3] = 0;
	for (s = 0, i = 0; i < il; i += 2)
		s += r[14 + ihl + i] << 8 | (i + 1 < il ? r[14 + ihl + i + 1] : 0);
	while (s >> 16)
		s = (s & 0xffff) + (s >> 16);
	s = ~s & 0xffff;
	r[14 + ihl + 2] = s >> 8; r[14 + ihl + 3] = s & 0xff;
	S.icmp_replies++;
	if (H->wifi_tx_async)
		H->wifi_tx_async(r, 14 + tot);	/* never block under the core lock */
	else if (H->wifi_tx)
		H->wifi_tx(r, 14 + tot);
}

/*
 * Standby helpers (T30 off): answer ARP for the T30's IP so it stays
 * reachable, and wake the T30 on a TCP connection attempt to one of its
 * services. The client retransmits its SYN and gets in once the T30 runs.
 */
static void standby_arp_reply(const uint8_t *req)
{
	uint8_t r[42];

	memcpy(r, req + 6, 6);			/* to the asker */
	memcpy(r + 6, t30_mac, 6);
	r[12] = 0x08; r[13] = 0x06;
	r[14] = 0; r[15] = 1; r[16] = 0x08; r[17] = 0; r[18] = 6; r[19] = 4;
	r[20] = 0; r[21] = 2;			/* reply */
	memcpy(r + 22, t30_mac, 6);
	memcpy(r + 28, t30_ip, 4);
	memcpy(r + 32, req + 22, 6);		/* asker's MAC + IP */
	memcpy(r + 38, req + 28, 4);
	if (H->wifi_tx)
		H->wifi_tx(r, sizeof(r));
}

static int standby_wake_port(unsigned port)
{
	return port == 22 || port == 80 || port == 443 || port == 554 || port == 8880;
}

static void standby_rx(const uint8_t *eth, int len)
{
	unsigned ihl, port;

	if (is_magic(eth, len)) {
		H->log("wifi: wake-on-lan packet\n");
		bridge_wake(BR_WAKE_WLAN);
		return;
	}
	if (dhcp_learn_down(eth, len))
		return;
	if (!t30_mac_known || !t30_ip_known || len < 42)
		return;
	if (eth[12] == 0x08 && eth[13] == 0x06 && eth[21] == 1 &&
	    !memcmp(eth + 38, t30_ip, 4)) {
		standby_arp_reply(eth);
		return;
	}
	if (eth[12] != 0x08 || eth[13] != 0x00 || memcmp(eth + 30, t30_ip, 4))
		return;
	ihl = (eth[14] & 0x0f) * 4;
	if (eth[23] == 1 && len >= (int)(14 + ihl + 8) && eth[14 + ihl] == 8 &&
	    eth[14 + ihl + 1] == 0 && !(eth[20] & 0x3f) && !eth[21]) {
		standby_icmp_reply(eth, len);	/* echo request, not fragmented */
		return;
	}
	if (eth[23] != 6)
		return;
	if (len < (int)(14 + ihl + 14))
		return;
	port = eth[14 + ihl + 2] << 8 | eth[14 + ihl + 3];
	/* SYN without ACK = a new connection */
	if ((eth[14 + ihl + 13] & 0x12) == 0x02 && standby_wake_port(port)) {
		H->log("wifi: connection to port %u, waking the T30\n", port);
		wake_port = (uint16_t)port;
		memcpy(wake_ip, eth + 26, 4);
		bridge_wake(BR_WAKE_WLAN);
	}
}

void bridge_wifi_rx(const uint8_t *eth, int len)
{
	unsigned t;

	if (st != ST_ON) {
		if (st == ST_OFF)
			standby_rx(eth, len);
		else if (is_magic(eth, len))
			bridge_wake(BR_WAKE_WLAN);
		return;		/* nobody to deliver to */
	}

	dhcp_learn_down(eth, len);
	if (len <= 0 || len > SPIF_MAX_PAYLOAD || wq_count == WQ_LEN) {
		S.wifi_drop++;
		return;
	}
	t = (wq_head + wq_count) % WQ_LEN;
	memcpy(wq[t], eth, len);
	wq_len[t] = len;
	wq_count++;
}

void bridge_spi_rx(const uint8_t *frame, int len)
{
	uint8_t type, flags;
	int n = spif_parse(frame, len, &type, &flags);

	S.spi_frames++;
	if (infl_k) {	/* did the frame we armed fit into what the T30 clocked? */
		if (len >= infl_bytes)
			wq_pop(infl_k);
		else
			S.spi_resend++;
		infl_k = 0;
	}
	if (n < 0) {
		S.spi_bad++;
		return;
	}
	if (type == SPIF_ETH && n >= 14 && memcmp(t30_mac, frame + SPIF_HDR + 6, 6)) {
		memcpy(t30_mac, frame + SPIF_HDR + 6, 6);
		t30_mac_known = 1;
		H->log("spi: T30 wlan0 MAC %02x:%02x:%02x:%02x:%02x:%02x\n",
		       t30_mac[0], t30_mac[1], t30_mac[2], t30_mac[3], t30_mac[4], t30_mac[5]);
	}
	if (type == SPIF_ETH && n >= 34 && frame[SPIF_HDR + 12] == 0x08 &&
	    frame[SPIF_HDR + 13] == 0x00 && frame[SPIF_HDR + 26] != 0 &&
	    memcmp(t30_ip, frame + SPIF_HDR + 26, 4)) {
		memcpy(t30_ip, frame + SPIF_HDR + 26, 4);
		t30_ip_known = 1;
		H->log("spi: T30 IP %u.%u.%u.%u\n", t30_ip[0], t30_ip[1], t30_ip[2], t30_ip[3]);
	}
	if (type == SPIF_ETH && n > 0)
		dhcp_learn_up(frame + SPIF_HDR, n);
	if (type == SPIF_ETH && n > 0 && H->wifi_tx) {
		S.spi_eth_up++;
		H->wifi_tx(frame + SPIF_HDR, n);
	}
}

int bridge_spi_next(uint8_t *frame)
{
	if (infl_k) {	/* no rx in between (not the SPI port's order): count as sent */
		wq_pop(infl_k);
		infl_k = 0;
	}
	if (!wq_count) {
		uint8_t info[SPIF_INFO_LEN + 1];
		int8_t rssi = 0;

		if (H->wifi_status) {
			memset(info, 0, sizeof(info));
			info[6] = H->wifi_status(info, &rssi) ? 1 : 0;
			info[7] = (uint8_t)rssi;
			info[SPIF_INFO_CAPS] = spi_caps;
			spif_build(frame, SPIF_IDLE, 0, spi_seq++, info,
				   spi_caps ? (int)sizeof(info) : SPIF_INFO_LEN);
		} else {
			spif_build(frame, SPIF_IDLE, 0, spi_seq++, NULL, 0);
		}
		return 0;
	}
	spif_build(frame, SPIF_ETH, wq_count > 1 ? SPIF_F_MORE : 0, spi_seq++,
		   wq[wq_head], wq_len[wq_head]);
	if (spi_caps & SPIF_CAP_SHORT) {
		infl_k = 1;
		infl_bytes = SPIF_HDR + wq_len[wq_head];
	} else {
		wq_pop(1);
	}
	return 1;
}

const struct bridge_stats *bridge_stats(void)
{
	return &S;
}
