/* Unit test: plain text from the T30 on the link UART is logged as
 * "t30 tx: ..." lines in the first 30 s after power-on, frames stay intact. */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "core/bridge_core.h"

static uint32_t ms = 1000;
static char logbuf[8192];
static int nhello;

static void w(const uint8_t *b, int l) { (void)b; (void)l; }
static int mcu(uint8_t c, uint8_t v) { (void)c; (void)v; return 0; }
static void pw(int on) { (void)on; }
static uint32_t mil(void) { return ms; }
static void lg(const char *f, ...)
{
	va_list ap;
	size_t n = strlen(logbuf);

	va_start(ap, f);
	vsnprintf(logbuf + n, sizeof(logbuf) - n, f, ap);
	va_end(ap);
	if (strstr(f, "hello"))
		nhello++;
}

static int fails;

static void expect(const char *what, int ok)
{
	if (!ok)
		fails++;
	printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
}

static void feed(const char *s)
{
	bridge_t30_rx((const uint8_t *)s, (int)strlen(s));
}

int main(void)
{
	static struct bridge_hal h;
	uint8_t hello[12] = { 0xaa, 0x55, 0xaa, 0x55, 0, 0, 0x00, 0x01, 0, 0, 0, 0 };

	h.t30_write = w; h.mcu_send = mcu; h.t30_power = pw; h.millis = mil;
	h.log = lg;
	bridge_init(&h, 0);

	ms += 50;
	feed("\r\nT30 TPL\r\nTPL: DDR up\r\n\x01\x02U-Boot SPL 2027.01 (Dec 03)\r\n");
	feed("Trying to boot ");
	feed("from Zeratul tag\n");
	ms += 10;
	bridge_t30_rx(hello, 12);
	expect("TPL line logged", strstr(logbuf, "t30 tx: T30 TPL\n") != NULL);
	expect("DDR line logged", strstr(logbuf, "t30 tx: TPL: DDR up\n") != NULL);
	expect("control bytes dropped", strstr(logbuf, "t30 tx: U-Boot SPL 2027.01 (Dec 03)\n") != NULL);
	expect("line split over two reads joined",
	       strstr(logbuf, "t30 tx: Trying to boot from Zeratul tag\n") != NULL);
	expect("hello frame still handled", nhello == 1);
	expect("no stray 'U' from the frame magic", strstr(logbuf, "t30 tx: U\n") == NULL &&
	       strstr(logbuf, "t30 tx: UU\n") == NULL);

	logbuf[0] = 0;
	ms += 31000;
	feed("late text\n");
	expect("no text logging 30 s after power-on", strstr(logbuf, "t30 tx:") == NULL);

	printf(fails ? "T30 TEXT: %d FAIL\n" : "T30 TEXT PASS\n", fails);
	return fails != 0;
}
