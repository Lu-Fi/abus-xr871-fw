# Changelog

Builds are named `apNN` (`HAL_EXT_BUILD` in `firmware/xr871/hal_ext.h`).
Details and hardware results: `docs/merge-2026-11-20.md`.

## ap50 (2026-12-19)
SPI link speed-up, measured on camera 4 (experiments ap45-ap49 on their own
branches; table in ABUS work/cam4/xr871net-perf/RESULTS.md). Kept only what
improves speed or ping:
- Table CRC-16 for the SPI frames (was bitwise; same CRC, wire-compatible):
  xr871net CPU 15-16 % -> 8-10 % with the matching T30 side.
- Downlink queue 24 frames (was 8): a 4 MB download tail-dropped ~2 % of the
  frames; download 683 -> ~900-1040 KB/s.
- Short transfers (SPIF_CAP_SHORT): a transfer ends at chip select (SPI
  STA.SSI), so the T30 may clock 256 bytes for idle polls and small
  frames; a queued frame is popped only when the transfer carried it, a cut
  one goes out again (stat `resend`). Ping min/avg 1-3 ms lower.
- The wifi watchdog lines (rejoin, tx-stuck reboot) reach the T30 log.
- Dropped after measuring: big 4096-byte transfers (10-15 % slower), a
  higher SPI clock (the T30 SSI DMA path limits, not the clock), re-arming
  before processing (XR871 stages are 60-100 us per transfer).
- Host test tests/spi_short.c.

## ap44 (2026-12-19)
- WLAN tx stuck after an AP outage: on 2026-12-19 the AP of the new
  camera restarted while the T30 slept. The XR871 joined again every 60 s
  (the ap37 tx watchdog) but sent no data frame for 20 min (AP capture:
  0 frames, no ARP reply, DHCP lease expired); 2026-12-06 on camera 3 was
  the same, fixed only by an XR871 reboot. The SDK linkoutput returns
  ERR_OK even when the net core refuses a frame, so the failures we count
  are ERR_MEM: no lwIP buffer, the net core keeps the frames it never
  sent, and a rejoin does not give them back.
  - Frames to the air are dropped while the station link is down (SDK
    link state), so they no longer queue in the net core during an outage.
  - After 2 rejoins without one good frame the XR871 reboots (about
    2.5 min after the stall); the power log boot record says
    cause 5 (BR_RST_TXSTUCK).
  - The 10 s diagnostics line shows tx_err by cause (no buffer), frames
    dropped while the link was down and the rejoin count.
- Not on a camera yet. Host tests 143/143 (wifi.c is SDK-only code).

## ap43 (2026-12-09)
- `t30 recover wipe` sends the word `wipe` as payload of debug request 6.
  xr871d with thingino PR #2418 wipes only on exactly that payload, so a
  damaged UART frame cannot erase the camera; it ignores ap42's empty
  recover request.
- Host test: tests/t30_dbg.c checks the payload.
- Not on a camera yet (camera 3 is out for repair).

## ap42 (2026-12-08)
- Service console `t30 recover wipe`: debug request 6 (recover). xr871d 0.10
  resets the T30 overlay (`firstboot -e -f`) and reboots, without the
  debug opt-in: the way back when the overlay is broken (2026-12-08 a
  sysupgrade wrote into the data partition; the shell opt-in was in that
  overlay, so only the clip helped). xr871d 0.10 also answers `t30 kmsg 1`
  (warnings) without the opt-in; the shell and `t30 kmsg all` stay opt-in.
- Camera 3 (xr871d 0.10 test build): `t30 recover wipe` answers at once,
  the T30 reboots after about 30 s with an empty overlay and the setup
  portal; WiFi, host key and SSH key restored over `t30 sh` in one step.
- Host test: tests/t30_dbg.c checks the recover frame.

## ap41 (2026-12-07)
- A PIR or key event wakes first (DSP rail request) and acknowledges the
  MCU afterwards. Every MCU write starts with the stock 22 ms MCU wake-up
  (2 ms pulse + 20 ms settle), so the old order put one write in front of
  the rail request.
- Camera 3, 3 real PIR wakes: MCU event -> wake 22 ms (was 44), wake ->
  T30 power-on 100 ms, PIR -> T30 hello 944 ms (was 956-966 with ap40,
  ~1340 with ap37).

## ap40 (2026-12-07)
- Wake rail wait 100 ms (was 500; camera 3 booted with 0..500 ms in the
  ap39 sweep). The T30 power-on no longer waits for the next 50 ms poll
  tick (`bridge_poll_wait()`); power-on now comes exactly 100 ms after
  the wake.
- Camera 3: 5 ssh wakes on USB, 3 ssh wakes on battery and 2 real PIR
  wakes, all booted first time: MCU PIR event -> wake 44 ms, wake ->
  T30 power-on 100 ms, PIR -> T30 hello 956-966 ms (was ~1340 ms). With
  the T30's 1.5 s to the first JPEG that is ~1.5 s from PIR to the
  picture instead of ~1.9 s.

## ap39 (2026-12-07)
- Service console `t30 rail MS` (0..2000, RAM only, 500 again after a
  reboot) sets the wait between the MCU's DSP rail request and the T30
  power GPIO on a wake. On a PIR wake that wait (500 ms) was most of the
  ~520 ms from the MCU event to the T30 power-on.
- Camera 3 (USB power, wake by ssh after 45 s off, 5 wakes per value):
  500, 300, 200, 100, 50 and 0 ms all booted the T30 every time, hello
  812-822 ms after power-on regardless of the wait. Power-on comes up to
  ~35 ms after the wait ends (50 ms core poll). New default in ap40.

## ap38 (2026-12-07)
- Console command `txdrop S` (S <= 600, 0 stops): every frame to the air
  fails for S seconds, a stale "connected" link on demand, to test the tx
  watchdog without touching the access point.
- Camera 3 (OTA from ap37, image 1, ap37 stays as fallback): `txdrop 45`
  -> after 33 s `wifi: no frame sent for 33 s while connected, rejoin #1`,
  deauth, scan, associated and WPA handshake done in 3 s; frames go out
  again when the drop ends (tx_err 40, then 0 new). The ap37 rejoin path
  is now shown on the hardware.

## ap37 (2026-12-06)
- TX watchdog: the SDK can keep a station link "connected" while no frame
  goes out (seen 2026-12-06 after the access point was replaced: every
  linkoutput failed for 37 min, no disconnect event). If no frame was sent
  for 30 s while connected, the XR871 rejoins the stored network, at most
  once per 60 s, and logs `wifi: no frame sent for N s while connected,
  rejoin #N`. The op task wakes every 5 s for this check.
- Camera 3: OTA from ap36 to ap37 (image 2, ap36 stays as fallback), joins,
  sleep and wake OK, tx_err 0. Rejoin shown on the camera with ap38's
  `txdrop`.

## ap36 (2026-12-05)
- Wall clock for the T30's first picture: after an NTP sync the T30
  (xr871d) sends its time as 0xdf T30_TIME (u64 ms since 1970, LE; not
  answered, values before 2020 ignored). The core counts on with a 64-bit
  millisecond clock (H->millis() wraps after 49.7 days) and returns it in
  XR_TIME at the next hello instead of 0, so the T30 has the right time
  before its streamer renders the OSD. Unknown until the first T30_TIME
  after an XR871 reboot. Test in tests/dhcp.c.
- Camera 3: the fast boot clock is set 0.22 s after the kernel starts,
  the first JPEG comes at 0.86 s.

## ap35 (2026-12-04)
- Debug channel over the UART link, independent of SPI/WiFi: the service
  console sends `t30 sh CMD` (0xdd param 1) to the T30, whose xr871d runs it
  with `/bin/sh -c` (30 s, 32 KiB) and returns the output as 0xde frames,
  printed as `t30> `. `t30 kmsg 0|1|all` forwards the T30 kernel log
  (`t30 kmsg> `), `t30 bootlog 0|1|all` re-sends that request after every
  hello, `t30 abort` stops a running command. Opt-in on the T30: xr871d 0.9
  refuses every request unless `/etc/xr871d.debug` exists.

## ap34 (2026-12-03)
- Text the T30 sends on the UART link outside a frame (TPL/SPL boot output)
  is logged on the console as `t30 tx: ...`, one line at a time.

## ap33 (2026-12-01)
- The boot record of the power log says why the XR871 booted: power on,
  reset (watchdog or reset pin, RAM kept), reset during boot, or our own
  reboot (console, firmware update), plus the CPU fault of the previous run
  and the boot count since power on. Taken from the RAM crash record.
- A power log record on every USB change, including the first USB answer
  after boot, so a cold boot shows whether USB was in or just pulled.
- The boot record carries the wake reason (was 0x000 in ap32).

## ap32 (2026-11-29)
- Power log in XR871 flash (0x1fc000-0x1fdfff, 2-sector ring of 32-byte
  records) that survives the low-battery power cut: cold boots, one record
  per % at or below 5 % on battery, and our {0x24} shutdown just before it
  is sent. Read with request 0xd7 / `xr871d -c powerlog`.
- 0xd6/0xd7 are only answered with param 0, so an xr871d that echoes the
  reply cannot start a frame ping-pong.

## ap31 (2026-11-28)
- Wake history on request 0xd6 (16 entries: age, reason, TCP port, source
  IP), shown by `xr871d -c wakes`. The hello log lists only the newest 4.

## ap30 (2026-11-28)
- Ping answers while the T30 sleeps (ICMP echo from the T30's MAC/IP).
- Wake history ring, logged at the T30 hello.

## ap29 (2026-11-26)
- A short key press (MCU event 0x06) wakes the T30.

## ap28 (2026-11-26)
- All lines into the T30 are parked (input, pull-down) while it is off, so
  it is no longer back-powered and boots on the next wake.
- Boot retries with growing off times (3/10/30/60/120 s).

## ap27 (2026-11-26)
- Wake order: MCU {0x05,0x07} first, T30 power 500 ms later; boot check
  (no hello within 20 s -> power-cycle).

## ap26 (2026-11-23)
- Standby DHCP renewals are sent from the lwIP thread.

## ap25 (2026-11-23)
- The XR871 renews the T30's DHCP lease while it sleeps.

## ap24 (2026-11-22)
- Red LED = charging, blue LED on T30 request 0xd5.

## ap23 (2026-11-22)
- Per-camera MAC from the eFuse chip ID.

## ap22 (2026-11-21)
- Charge restart, low-battery shutdown, T2E/T2F in status.

## ap21 and earlier (2026-11-20/21)
- Lossless T30 RX ring, CRC16 frames, credential check (ap21); WiFi receive
  path never stalls (ap20); frame magic inside a payload is data (ap19);
  service extensions 0xd0..0xdc (ap18).
