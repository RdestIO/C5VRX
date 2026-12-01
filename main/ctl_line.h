/* C5VRX-5 by Twotoz and the C5VRX contributors; control line protocol added in
 * the RdestIO/C5VRX fork (docs/CTL_UART.md). Pure logic, host-tested in
 * test/test_ctl_line.c.
 *
 * One-wire half-duplex UART on D6/GPIO11, used only with Clock Pin D10 ON
 * (then D6 carries no DAC bit). The host (an ESP32-P4 air box) asks, the C5
 * answers; the C5 never talks first. Lines are ASCII, NMEA style:
 *   request  ">" body "*" hh "\n"     reply  "<" body "*" hh "\n"
 * hh = two upper-case hex digits, XOR of the body bytes. "\r" is ignored;
 * anything outside a framed line (the ROM boot log, noise) is skipped. */
#ifndef CTL_LINE_H
#define CTL_LINE_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define CTL_PROTO 1
#define CTL_BODY_MAX 63          /* request body characters */
#define CTL_REPLY_MAX 640        /* a formatted reply line, with frame and NUL (64-channel chans ~520) */
#define CTL_FREQ_MIN 4900        /* "freq <MHz>" range (rf.h RF_TUNE_MIN_MHZ / MAX) */
#define CTL_FREQ_MAX 6000

typedef enum {
    CTL_NONE = 0,                /* nothing complete yet */
    CTL_ID,                      /* "id"            -> "id C5VRX fw=<id> proto=1 clock=1" */
    CTL_CHANS,                   /* "chans"         -> "chans R1:5658 R2:5695 ..." */
    CTL_QUERY,                   /* "q"             -> "q ch=R1 freq=5658 video=1 std=AUTO scan=0 busy=0 up=<s>" */
    CTL_SET_CH,                  /* "ch <name>"     -> "ok ch=<name> freq=<MHz>" | "err ch busy|bad|timeout" */
    CTL_SET_STD,                 /* "std AUTO|NTSC|PAL" -> "ok std=<mode>" | "err std ..." */
    CTL_SCAN,                    /* "scan"          -> "ok scan=1" | "err scan busy|timeout" */
    CTL_SET_FREQ,                /* "freq <MHz>"    -> "ok freq=<MHz> ch=<name>|MAN" | "err freq busy|bad|timeout" */
    CTL_BAD,                     /* framed and checked, but no such command or argument -> "err ? bad" */
} ctl_cmd_t;

typedef struct {
    char body[CTL_BODY_MAX + 4]; /* body + "*hh" while collecting */
    unsigned len;
    int in_line;
    unsigned bad_frames;         /* framed lines dropped: checksum, length */
} ctl_rx_t;

typedef struct {
    ctl_cmd_t cmd;
    int arg;                     /* CTL_SET_CH: channel index; CTL_SET_STD: 0 AUTO, 1 NTSC, 2 PAL; CTL_SET_FREQ: MHz */
} ctl_request_t;

static const char *const ctl_std_names[3] = {"AUTO", "NTSC", "PAL"};

static inline uint8_t ctl_xor(const char *s, size_t n)
{
    uint8_t x = 0;
    for (size_t i = 0; i < n; ++i) x ^= (uint8_t)s[i];
    return x;
}

static inline int ctl_hex(char c)
{
    return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
}

/* Parses a checked body. names = the channel table (index order), n names. */
static inline ctl_request_t ctl_parse(const char *body, const char *const *names, unsigned n)
{
    ctl_request_t r = {CTL_BAD, -1};
    if (!strcmp(body, "id")) r.cmd = CTL_ID;
    else if (!strcmp(body, "chans")) r.cmd = CTL_CHANS;
    else if (!strcmp(body, "q")) r.cmd = CTL_QUERY;
    else if (!strcmp(body, "scan")) r.cmd = CTL_SCAN;
    else if (!strncmp(body, "ch ", 3)) {
        for (unsigned i = 0; i < n; ++i)
            if (!strcmp(body + 3, names[i])) { r.cmd = CTL_SET_CH; r.arg = (int)i; }
    } else if (!strncmp(body, "freq ", 5)) {
        const char *d = body + 5;
        int v = 0, k = 0;
        while (k < 5 && d[k] >= '0' && d[k] <= '9') v = v * 10 + (d[k++] - '0');
        if (k == 4 && !d[k] && d[0] != '0' && v >= CTL_FREQ_MIN && v <= CTL_FREQ_MAX) { r.cmd = CTL_SET_FREQ; r.arg = v; }
    } else if (!strncmp(body, "std ", 4)) {
        for (int i = 0; i < 3; ++i)
            if (!strcmp(body + 4, ctl_std_names[i])) { r.cmd = CTL_SET_STD; r.arg = i; }
    }
    return r;
}

/* Feeds one received byte. Returns CTL_NONE until a framed request with a good
 * checksum is complete; then its command (body NUL-terminated in rx->body). */
static inline ctl_request_t ctl_feed(ctl_rx_t *rx, char c, const char *const *names, unsigned n)
{
    const ctl_request_t none = {CTL_NONE, -1};
    if (c == '>') { rx->in_line = 1; rx->len = 0; return none; }   /* a new frame always restarts */
    if (!rx->in_line || c == '\r') return none;
    if (c != '\n') {
        if (rx->len >= sizeof(rx->body) - 1) { rx->in_line = 0; ++rx->bad_frames; }
        else rx->body[rx->len++] = c;
        return none;
    }
    rx->in_line = 0;
    if (rx->len < 3 || rx->body[rx->len - 3] != '*') { ++rx->bad_frames; return none; }
    const int hi = ctl_hex(rx->body[rx->len - 2]), lo = ctl_hex(rx->body[rx->len - 1]);
    const unsigned blen = rx->len - 3;
    if (hi < 0 || lo < 0 || blen > CTL_BODY_MAX || ctl_xor(rx->body, blen) != (uint8_t)(hi << 4 | lo)) {
        ++rx->bad_frames;
        return none;
    }
    rx->body[blen] = 0;
    return ctl_parse(rx->body, names, n);
}

/* Frames a reply body: "<" body "*hh\n". Returns the length, 0 if it does not fit. */
static inline size_t ctl_frame(char *out, size_t cap, const char *body)
{
    const size_t n = strlen(body);
    if (n + 6 > cap) return 0;
    out[0] = '<';
    memcpy(out + 1, body, n);
    snprintf(out + 1 + n, cap - 1 - n, "*%02X\n", ctl_xor(body, n));
    return n + 5;
}

/* Frames in place: the body is already at line + 1 (NUL-terminated). Writes
 * the leading '<' and "*hh\n". Returns the length, 0 if it does not fit. */
static inline size_t ctl_seal(char *line, size_t cap)
{
    const size_t n = strlen(line + 1);
    if (n + 6 > cap) return 0;
    line[0] = '<';
    snprintf(line + 1 + n, cap - 1 - n, "*%02X\n", ctl_xor(line + 1, n));
    return n + 5;
}

/* Frames a request the same way with ">" (host side, tests, tools). */
static inline size_t ctl_frame_request(char *out, size_t cap, const char *body)
{
    const size_t m = ctl_frame(out, cap, body);
    if (m) out[0] = '>';
    return m;
}

#endif
