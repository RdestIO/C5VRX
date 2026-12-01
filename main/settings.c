/* C5VRX-5 by Twotoz and the C5VRX contributors: persisted settings (NVS
 * namespace c5vrx5, separate from older generations). */
#include "receiver.h"
#include <stdio.h>
#include "nvs.h"
#include "rf.h"
#include "output_level.h"

#define NAMESPACE "c5vrx5"
#define SETTINGS_VERSION 1u

typedef struct {
    uint8_t version, channel, std_mode, reserved;
} settings_t;

bool blob_load(const char *key, void *data, size_t size)
{
    nvs_handle_t h;
    if (nvs_open(NAMESPACE, NVS_READONLY, &h) != ESP_OK) return false;
    size_t length = size;
    esp_err_t err = nvs_get_blob(h, key, data, &length);
    nvs_close(h);
    return err == ESP_OK && length == size;
}

bool blob_store(const char *key, const void *data, size_t size)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, key, data, size);
        if (err == ESP_OK) err = nvs_commit(h);
        nvs_close(h);
    }
    if (err != ESP_OK) printf("NVS store key=%s err=%s\n", key, esp_err_to_name(err));
    return err == ESP_OK;
}

void settings_save(void)
{
    settings_t s = {SETTINGS_VERSION, (uint8_t)rf_channel_index(), (uint8_t)s_std_mode, 0};
    /* RdestIO fork: a hand-set frequency (channel byte RF_CHANNEL_MANUAL) under
     * its own key, so the settings blob keeps its format; an older firmware
     * ignores the out-of-table channel byte and starts on its default. */
    if (s.channel == RF_CHANNEL_MANUAL) {
        uint16_t mhz = rf_frequency_mhz(), old_mhz;
        if (!blob_load("man_mhz", &old_mhz, sizeof(old_mhz)) || old_mhz != mhz)
            (void)blob_store("man_mhz", &mhz, sizeof(mhz));
    }
    settings_t old;
    if (blob_load("settings", &old, sizeof(old)) && old.version == s.version &&
        old.channel == s.channel && old.std_mode == s.std_mode) return;   /* flash wear */
    (void)blob_store("settings", &s, sizeof(s));
}

void settings_load(void)
{
    /* Independent key preserves the existing channel/standard blob format. */
    uint8_t output;
    if (blob_load("output", &output, sizeof(output)) && output < OUTPUT_LEVELS)
        (void)transport_set_output(output);
    settings_t s;
    if (!blob_load("settings", &s, sizeof(s)) || s.version != SETTINGS_VERSION) return;
    uint16_t mhz;
    if (s.channel < FPV_CHANNELS) (void)rf_set_channel(s.channel);
    else if (s.channel == RF_CHANNEL_MANUAL && blob_load("man_mhz", &mhz, sizeof(mhz))) (void)rf_set_frequency(mhz);
    if (s.std_mode <= STD_MODE_PAL) s_std_mode = (std_mode_t)s.std_mode;
}

bool settings_prefs_load(settings_prefs_t *p)
{
    return blob_load("prefs", p, sizeof(*p)) && p->version == SETTINGS_PREFS_VERSION;
}

void settings_prefs_store(const settings_prefs_t *p)
{
    settings_prefs_t old;
    if (blob_load("prefs", &old, sizeof(old)) && old.version == p->version && old.filter_select == p->filter_select &&
        old.gain_mode == p->gain_mode && old.dfilt_mode == p->dfilt_mode) return;   /* flash wear */
    (void)blob_store("prefs", p, sizeof(*p));
}

void settings_save_output(unsigned level)
{
    if (level >= OUTPUT_LEVELS) return;
    const uint8_t output = (uint8_t)level;
    uint8_t old;
    if (blob_load("output", &old, sizeof(old)) && old == output) return;
    (void)blob_store("output", &output, sizeof(output));
}

