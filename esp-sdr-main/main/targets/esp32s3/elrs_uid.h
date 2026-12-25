/* Binding UID kept in flash (NVS), so ELRSHOP needs no UID from the host. Included by
 * receiver.c.
 *
 *   ELRSUID?              ELRSUID SET or ELRSUID NONE. The UID itself is never sent.
 *   ELRSUID <hex>         store UID bytes 2-5 (8 digits) or the whole UID (12 digits)
 *   ELRSUID CLEAR         forget it
 *   ELRSPHRASE <phrase>   store the UID of an ExpressLRS binding phrase, not the phrase
 *
 * NVS is not encrypted: whoever can read the flash can read the UID. */
#include "esp_rom_md5.h"
#include "nvs.h"

#define ELRS_NVS_SPACE "elrs"
#define ELRS_NVS_KEY   "uid"

static bool elrs_uid_load(uint8_t uid[4]) {
    nvs_handle_t nvs;
    if (nvs_open(ELRS_NVS_SPACE, NVS_READONLY, &nvs) != ESP_OK) return false;
    size_t size = 4;
    bool ok = nvs_get_blob(nvs, ELRS_NVS_KEY, uid, &size) == ESP_OK && size == 4;
    nvs_close(nvs);
    return ok;
}
/* A null uid clears the stored one. */
static bool elrs_uid_save(const uint8_t *uid) {
    nvs_handle_t nvs;
    if (nvs_open(ELRS_NVS_SPACE, NVS_READWRITE, &nvs) != ESP_OK) return false;
    esp_err_t e = uid ? nvs_set_blob(nvs, ELRS_NVS_KEY, uid, 4) : nvs_erase_key(nvs, ELRS_NVS_KEY);
    if (!uid && e == ESP_ERR_NVS_NOT_FOUND) e = ESP_OK;
    if (e == ESP_OK) e = nvs_commit(nvs);
    nvs_close(nvs);
    return e == ESP_OK;
}

/* Exactly 2 * n hex digits followed by the end of the string or a space. */
static bool elrs_hex(const char *s, uint8_t *out, unsigned n) {
    for (unsigned i = 0; i < 2 * n; i++) {
        char ch = s[i] | 32;
        unsigned v = ch >= '0' && ch <= '9' ? ch - '0' : ch >= 'a' && ch <= 'f' ? ch - 'a' + 10 : 16;
        if (s[i] < '0' || v > 15) return false;
        out[i / 2] = (uint8_t)(i & 1 ? out[i / 2] << 4 | v : v);
    }
    return !s[2 * n] || s[2 * n] == ' ';
}

static bool elrs_uid_command(const char *line) {
    uint8_t uid[6];
    if (!strcmp(line, "ELRSUID?")) {
        reply(elrs_uid_load(uid) ? "ELRSUID SET\n" : "ELRSUID NONE\n");
    } else if (!strcmp(line, "ELRSUID CLEAR")) {
        reply(elrs_uid_save(NULL) ? "OK\n" : "ERR nvs\n");
    } else if (!strncmp(line, "ELRSUID ", 8)) {
        const size_t digits = strlen(line + 8);
        if ((digits != 8 && digits != 12) || !elrs_hex(line + 8, uid, digits / 2))
            reply("ERR args\n");
        else
            reply(elrs_uid_save(uid + digits / 2 - 4) ? "OK\n" : "ERR nvs\n");
    } else if (!strncmp(line, "ELRSPHRASE ", 11) && line[11]) {
        /* The UID is the start of the MD5 of the compiler flag that carries the phrase. */
        uint8_t digest[ESP_ROM_MD5_DIGEST_LEN];
        md5_context_t md5;
        esp_rom_md5_init(&md5);
        esp_rom_md5_update(&md5, "-DMY_BINDING_PHRASE=\"", 21);
        esp_rom_md5_update(&md5, line + 11, strlen(line + 11));
        esp_rom_md5_update(&md5, "\"", 1);
        esp_rom_md5_final(digest, &md5);
        reply(elrs_uid_save(digest + 2) ? "OK\n" : "ERR nvs\n");
        memset(digest, 0, sizeof(digest));
    } else
        return false;
    memset(uid, 0, sizeof(uid));
    return true;
}
