/* C5VRX-5 by Twotoz and the C5VRX contributors; RdestIO/C5VRX fork: host test
 * of the control line protocol (main/ctl_line.h, docs/CTL_UART.md).
 *
 *   cc -O2 -std=c11 -Wall -Wextra -Werror -I../main test_ctl_line.c -o t && ./t
 */
#include <stdio.h>
#include <string.h>
#include "ctl_line.h"

static unsigned s_fail, s_run;
static void check(const char *name, int ok)
{
    ++s_run;
    printf("%-4s %s\n", ok ? "ok" : "FAIL", name);
    s_fail += !ok;
}

static const char *const NAMES[] = {"R1", "R2", "A1", "L8"};
#define NN 4u

/* Feeds a whole string, returns the last non-NONE request (cmd CTL_NONE if none) and how many came. */
static ctl_request_t feed(ctl_rx_t *rx, const char *s, unsigned *count)
{
    ctl_request_t last = {CTL_NONE, -1};
    *count = 0;
    for (; *s; ++s) {
        const ctl_request_t r = ctl_feed(rx, *s, NAMES, NN);
        if (r.cmd != CTL_NONE) { last = r; ++*count; }
    }
    return last;
}

static ctl_request_t one(const char *body)
{
    char line[96];
    ctl_rx_t rx = {0};
    unsigned n;
    ctl_frame_request(line, sizeof(line), body);
    return feed(&rx, line, &n);
}

int main(void)
{
    char line[CTL_REPLY_MAX];

    /* framing and checksum: ">q*71\n" ('q' = 0x71) */
    check("frame request q", ctl_frame_request(line, sizeof(line), "q") == 6 && !strcmp(line, ">q*71\n"));
    check("frame reply ok", ctl_frame(line, sizeof(line), "ok std=PAL") > 0 &&
                            line[0] == '<' && line[strlen(line) - 1] == '\n');
    {
        char sealed[64];
        snprintf(sealed + 1, sizeof(sealed) - 1, "ok std=PAL");
        const size_t m = ctl_seal(sealed, sizeof(sealed));
        ctl_frame(line, sizeof(line), "ok std=PAL");
        check("seal in place = frame", m == strlen(line) && !strcmp(sealed, line));
    }
    check("frame too small", ctl_frame(line, 6, "abc") == 0 && ctl_frame(line, 9, "abc") == 8);

    check("id", one("id").cmd == CTL_ID);
    check("chans", one("chans").cmd == CTL_CHANS);
    check("q", one("q").cmd == CTL_QUERY);
    check("scan", one("scan").cmd == CTL_SCAN);
    ctl_request_t r = one("ch A1");
    check("ch A1 = index 2", r.cmd == CTL_SET_CH && r.arg == 2);
    r = one("ch L8");
    check("ch L8 = index 3", r.cmd == CTL_SET_CH && r.arg == 3);
    check("ch unknown name", one("ch R9").cmd == CTL_BAD);
    check("ch lower case", one("ch r1").cmd == CTL_BAD);
    check("ch no space", one("chR1").cmd == CTL_BAD);
    r = one("std PAL");
    check("std PAL", r.cmd == CTL_SET_STD && r.arg == 2);
    check("std bad", one("std SECAM").cmd == CTL_BAD);
    r = one("freq 5300");
    check("freq 5300", r.cmd == CTL_SET_FREQ && r.arg == 5300);
    r = one("freq 4900");
    check("freq 4900 (min)", r.cmd == CTL_SET_FREQ && r.arg == 4900);
    r = one("freq 6000");
    check("freq 6000 (max)", r.cmd == CTL_SET_FREQ && r.arg == 6000);
    check("freq 4899", one("freq 4899").cmd == CTL_BAD);
    check("freq 6001", one("freq 6001").cmd == CTL_BAD);
    check("freq 05300", one("freq 05300").cmd == CTL_BAD);
    check("freq +530", one("freq +530").cmd == CTL_BAD);
    check("freq 5300.5", one("freq 5300.5").cmd == CTL_BAD);
    check("freq 5300 trailing space", one("freq 5300 ").cmd == CTL_BAD);
    check("freq empty", one("freq ").cmd == CTL_BAD);
    check("freq 53000", one("freq 53000").cmd == CTL_BAD);
    check("unknown command", one("reboot").cmd == CTL_BAD);
    check("empty body", one("").cmd == CTL_BAD);

    ctl_rx_t rx = {0};
    unsigned n;
    /* the ROM boot log before a request is skipped; CRLF accepted; lower-case hex accepted */
    r = feed(&rx, "ESP-ROM:esp32c5-eco2-20250121\r\nrst:0x1 (POWERON),boot:0x1c\r\n>q*71\r\n", &n);
    check("boot log then q", n == 1 && r.cmd == CTL_QUERY && rx.bad_frames == 0);
    r = feed(&rx, ">ch R2*", &n);
    check("partial line: nothing yet", n == 0);
    char ck[8];
    snprintf(ck, sizeof(ck), "%02x\n", ctl_xor("ch R2", 5));
    r = feed(&rx, ck, &n);
    check("rest of the line, lower-case hex", n == 1 && r.cmd == CTL_SET_CH && r.arg == 1);
    /* our own echo (a reply line) is ignored */
    ctl_frame(line, sizeof(line), "q ch=R1 freq=5658 video=1 std=AUTO scan=0 busy=0 up=12");
    r = feed(&rx, line, &n);
    check("own reply echo ignored", n == 0 && rx.bad_frames == 0);
    /* bad checksum, missing checksum, bad hex: dropped and counted */
    feed(&rx, ">q*70\n>q\n>q*7G\n", &n);
    check("bad frames dropped", n == 0 && rx.bad_frames == 3);
    /* a new '>' restarts a frame (lost newline) */
    r = feed(&rx, ">ch R1>q*71\n", &n);
    check("restart on >", n == 1 && r.cmd == CTL_QUERY);
    /* too long: dropped, then the next frame works */
    char longl[200];
    memset(longl, 'x', sizeof(longl));
    longl[0] = '>';
    memcpy(longl + 150, "*00\n", 5);
    feed(&rx, longl, &n);
    check("overlong dropped", n == 0 && rx.bad_frames == 4);
    r = feed(&rx, ">scan*", &n);
    snprintf(ck, sizeof(ck), "%02X\n", ctl_xor("scan", 4));
    r = feed(&rx, ck, &n);
    check("next frame after overlong", n == 1 && r.cmd == CTL_SCAN);
    /* the longest body (63) passes, 64 is dropped */
    char body[70];
    memset(body, 'a', 63);
    body[63] = 0;
    ctl_frame_request(line, sizeof(line), body);
    unsigned before = rx.bad_frames;
    r = feed(&rx, line, &n);
    check("63-char body framed (bad command)", n == 1 && r.cmd == CTL_BAD && rx.bad_frames == before);
    memset(body, 'a', 64);
    body[64] = 0;
    ctl_frame_request(line, sizeof(line), body);
    r = feed(&rx, line, &n);
    check("64-char body dropped", n == 0 && rx.bad_frames == before + 1);

    printf("%u/%u passed\n", s_run - s_fail, s_run);
    return s_fail != 0;
}
