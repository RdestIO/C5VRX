/* C5VRX-5 by Twotoz and the C5VRX contributors; control line on D6 added in
 * the RdestIO/C5VRX fork (docs/CTL_UART.md, protocol in ctl_line.h).
 *
 * One-wire half-duplex UART1 on D6/GPIO11, 115200 8N1, open drain (the host
 * side carries the pull-up and a series resistor). Only with Clock Pin D10
 * ON: then the DAC's bit 2 is on D3/GPIO7 and D6 is free. The host asks, the
 * C5 answers; our own transmitted bytes come back on RX and are skipped by the
 * framing (a reply starts with '<', a request with '>').
 *
 * Settings change in the control task, through s_commands, exactly like the
 * console keys; this task never touches RF or video itself. */
#include "receiver.h"
#include "ctl_line.h"
#include "experimental.h"
#include "rf.h"
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define CTL_UART_NUM   UART_NUM_1
#define CTL_GPIO       11
#define CTL_BAUD       115200
#define CTL_SET_WAIT_MS 2000      /* retune / standard: the control task answers well inside */
#define CTL_SCAN_WAIT_MS 2000     /* until the scan has started */
#define CTL_MIN_HEAP   12000      /* UART driver + task need ~5 KB; keep the rest for the receiver */

static const char *s_names[FPV_CHANNELS];
static ctl_rx_t s_rx;
static uint8_t s_token;
static unsigned s_requests, s_sets;

/* One buffer for every reply: the body is written at s_line + 1 and framed in place. */
static char s_line[CTL_REPLY_MAX];
#define BODY (s_line + 1)
#define BODY_CAP (sizeof(s_line) - 6)

/* Queues a command for the control task and waits until it ran.
 * Returns 1 done, 0 refused, -1 queue full, -2 timeout. until_started: also
 * return 1 as soon as the channel scan runs. */
static int run(int kind, unsigned arg, unsigned wait_ms, bool until_started)
{
    const int code = kind | (int)(++s_token) << 8 | (int)(arg & 0xFFu) | (int)(arg >> 8 & 0x7Fu) << 24;
    if (!s_commands || xQueueSend(s_commands, &code, 0) != pdTRUE) return -1;
    const int64_t until = esp_timer_get_time() + (int64_t)wait_ms * 1000;
    while (esp_timer_get_time() < until) {
        if (s_cmd_done_code == code) return s_cmd_done_ok ? 1 : 0;
        if (until_started && s_channel_scan) return 1;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return -2;
}

static const char *why(int rc) { return rc == -2 ? "timeout" : "busy"; }

static bool busy(void) { return menu_status_active() || (s_scan_active && !s_channel_scan); }

static void handle(ctl_request_t r)
{
    char *const body = BODY;
    ++s_requests;
    switch (r.cmd) {
    case CTL_ID:
        snprintf(body, BODY_CAP, "id C5VRX fw=%s proto=%d clock=%u rx_bad=%u", firmware_id(), CTL_PROTO,
                 experimental_clock_d10(), s_rx.bad_frames);
        break;
    case CTL_CHANS: {
        size_t n = (size_t)snprintf(body, BODY_CAP, "chans");
        for (unsigned i = 0; i < FPV_CHANNELS && n < BODY_CAP; ++i)
            n += (size_t)snprintf(body + n, BODY_CAP - n, " %s:%u", s_names[i], rf_channel_freq(i));
        break;
    }
    case CTL_QUERY: {
        const int64_t video_at = s_last_video_us, now = esp_timer_get_time();
        snprintf(body, BODY_CAP, "q ch=%s freq=%u video=%u std=%s scan=%u busy=%u up=%lld", rf_channel()->name,
                 rf_frequency_mhz(), video_at && now - video_at < 500000, ctl_std_names[s_std_mode <= STD_MODE_PAL ? s_std_mode : 0],
                 s_channel_scan, busy(), (long long)(now / 1000000));
        break;
    }
    case CTL_SET_CH: {
        int rc = busy() || s_channel_scan ? 0 : run(CMD_SET_CHANNEL, (unsigned)r.arg, CTL_SET_WAIT_MS, false);
        if (rc == 1) snprintf(body, BODY_CAP, "ok ch=%s freq=%u", rf_channel()->name, rf_frequency_mhz());
        else snprintf(body, BODY_CAP, "err ch %s", why(rc));
        ++s_sets;
        printf("CTL ch %s -> %s\n", s_names[r.arg], body);
        break;
    }
    case CTL_SET_FREQ: {
        int rc = busy() || s_channel_scan ? 0 : run(CMD_SET_FREQ, (unsigned)r.arg, CTL_SET_WAIT_MS, false);
        if (rc == 1) snprintf(body, BODY_CAP, "ok freq=%u ch=%s", rf_frequency_mhz(), rf_channel()->name);
        else snprintf(body, BODY_CAP, "err freq %s", why(rc));
        ++s_sets;
        printf("CTL freq %d -> %s\n", r.arg, body);
        break;
    }
    case CTL_SET_STD: {
        int rc = busy() ? 0 : run(CMD_SET_STD, (unsigned)r.arg, CTL_SET_WAIT_MS, false);
        if (rc == 1) snprintf(body, BODY_CAP, "ok std=%s", ctl_std_names[s_std_mode <= STD_MODE_PAL ? s_std_mode : 0]);
        else snprintf(body, BODY_CAP, "err std %s", why(rc));
        ++s_sets;
        printf("CTL std %s -> %s\n", ctl_std_names[r.arg], body);
        break;
    }
    case CTL_SCAN: {
        int rc = busy() || s_channel_scan ? 0 : run(CMD_CTL_SCAN, 0, CTL_SCAN_WAIT_MS, true);
        if (rc == 1) snprintf(body, BODY_CAP, "ok scan=1");
        else snprintf(body, BODY_CAP, "err scan %s", why(rc));
        ++s_sets;
        printf("CTL scan -> %s\n", body);
        break;
    }
    default: {
        char word[9] = "?";
        sscanf(s_rx.body, "%8s", word);
        snprintf(body, BODY_CAP, "err %s bad", word);
        break;
    }
    }
    const size_t n = ctl_seal(s_line, sizeof(s_line));
    if (n) (void)uart_write_bytes(CTL_UART_NUM, s_line, n);
}

static void ctl_task(void *arg)
{
    (void)arg;
    uint8_t buf[32];
    for (;;) {
        const int n = uart_read_bytes(CTL_UART_NUM, buf, sizeof(buf), pdMS_TO_TICKS(50));
        for (int i = 0; i < n; ++i) {
            const ctl_request_t r = ctl_feed(&s_rx, (char)buf[i], s_names, FPV_CHANNELS);
            if (r.cmd != CTL_NONE) handle(r);
        }
    }
}

void ctl_uart_start(void)
{
    if (!experimental_clock_d10()) {
        printf("CTL_UART off (Clock Pin D10 OFF: D6/GPIO11 carries DAC bit 2)\n");
        return;
    }
    const unsigned heap = (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    if (heap < CTL_MIN_HEAP) {
        printf("CTL_UART off (internal heap %u < %u)\n", heap, CTL_MIN_HEAP);
        return;
    }
    for (unsigned i = 0; i < FPV_CHANNELS; ++i) s_names[i] = rf_channel_name(i);
    const uart_config_t cfg = {
        .baud_rate = CTL_BAUD, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(CTL_UART_NUM, 256, 0, 0, NULL, 0);
    if (err == ESP_OK) err = uart_param_config(CTL_UART_NUM, &cfg);
    if (err == ESP_OK) err = uart_set_pin(CTL_UART_NUM, CTL_GPIO, CTL_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err == ESP_OK) err = gpio_od_enable(CTL_GPIO);       /* one wire: never drive high */
    if (err == ESP_OK) err = gpio_pullup_en(CTL_GPIO);
    if (err == ESP_OK && xTaskCreate(ctl_task, "ctl_uart", 2560, NULL, 2, NULL) != pdPASS) err = ESP_ERR_NO_MEM;
    printf("CTL_UART %s gpio=%d baud=%d proto=%d heap_internal=%u err=%s\n", err == ESP_OK ? "on" : "FAILED", CTL_GPIO,
           CTL_BAUD, CTL_PROTO, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), esp_err_to_name(err));
    if (err != ESP_OK) (void)uart_driver_delete(CTL_UART_NUM);
}
