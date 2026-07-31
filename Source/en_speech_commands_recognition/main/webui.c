// Wireless phone interface for the Pet Dog.
// Step 1: just create a WiFi network the phone can join. No web page yet.
//
// IMPORTANT DESIGN RULE: nothing in this file may crash the robot.
// If WiFi cannot start, we log why and give up quietly — the dog must keep
// listening and moving. That is why this file never uses ESP_ERROR_CHECK(),
// which reboots the chip on failure.

#include <string.h>
#include <stdio.h>  // snprintf, vsnprintf
#include <stdlib.h> // atoi, strtoul
#include <stdarg.h> // va_list — lets webui_log() take printf-style arguments

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"   // xQueueSend — how we reach the servo task
#include "freertos/semphr.h"  // mutex protecting the log ring buffer
#include "esp_http_server.h"  // the tiny web server built into ESP-IDF

#include "esp_wifi.h"     // the WiFi driver
#include "esp_event.h"    // the "something happened" notification system
#include "esp_netif.h"    // the TCP/IP layer that gives us an IP address
#include "esp_log.h"      // ESP_LOGI(...) prints tagged lines to the monitor
#include "esp_heap_caps.h"// lets us print how much RAM is left
#include "nvs_flash.h"    // small key/value store in flash — WiFi needs it

#include "webui.h"
#include "dfplayer.h" // music playlists live on the DFPlayer

#define AP_SSID     "PetDog"
#define AP_PASSWORD "jollyjolly" // WPA2 requires at least 8 characters
#define AP_CHANNEL  1
#define AP_MAX_CONN 4

static const char *TAG = "webui"; // prefix shown on every log line from this file

// Run one setup call. If it fails, log which step broke and bail out of
// petdog_wifi_start() by returning — never abort the whole program.
#define TRY(call)                                                        \
    do                                                                   \
    {                                                                    \
        esp_err_t _e = (call);                                           \
        if (_e != ESP_OK)                                                \
        {                                                                \
            ESP_LOGE(TAG, "%s failed: %s — giving up on WiFi, speech keeps running", \
                     #call, esp_err_to_name(_e));                        \
            return;                                                      \
        }                                                                \
    } while (0)

static void log_free_ram(const char *when)
{
    // Internal RAM is the scarce one. PSRAM is the big 8 MB external chip.
    ESP_LOGI(TAG, "RAM %s: internal=%u bytes, PSRAM=%u bytes", when,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
}

// ---------------------------------------------------------------------------
// Log ring buffer — the speech task writes lines here, the phone reads them
// ---------------------------------------------------------------------------
//
// A "ring buffer" is a fixed-size array we keep writing round and round. Line
// number N lives at slot (N % LOG_LINES), so the newest 40 lines overwrite the
// oldest ones and memory use never grows.
//
// log_next counts every line ever written. The phone remembers the last count
// it saw and asks "give me everything after 123", which is how it gets only
// new lines without us tracking who is connected.

#define LOG_LINES 40  // how many past lines we remember
#define LOG_LEN   112 // max characters per line, including the terminating 0

static char log_ring[LOG_LINES][LOG_LEN];
static uint32_t log_next = 0;
static SemaphoreHandle_t log_lock = NULL; // stops two tasks writing at once

void webui_log(const char *fmt, ...)
{
    // The speech task may start logging before petdog_wifi_start() has created
    // the mutex. Dropping those first few lines is fine and keeps this safe.
    if (log_lock == NULL)
    {
        return;
    }
    if (xSemaphoreTake(log_lock, pdMS_TO_TICKS(20)) != pdTRUE)
    {
        return; // never block the speech pipeline waiting for the log
    }

    char *slot = log_ring[log_next % LOG_LINES];

    va_list ap;
    va_start(ap, fmt);
    vsnprintf(slot, LOG_LEN, fmt, ap);
    va_end(ap);

    // We separate lines with '\n' when sending, so a newline *inside* a line
    // would confuse the phone. Replace any with spaces.
    for (char *p = slot; *p; p++)
    {
        if (*p == '\n' || *p == '\r')
        {
            *p = ' ';
        }
    }

    log_next++;
    xSemaphoreGive(log_lock);
}

// The phone asks: GET /log?since=123
// We reply with the new count on the first line, then each new line after it.
static esp_err_t log_get_handler(httpd_req_t *req)
{
    char query[40];
    char value[16];
    uint32_t since = 0;

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "since", value, sizeof(value)) == ESP_OK)
    {
        since = (uint32_t)strtoul(value, NULL, 10);
    }

    httpd_resp_set_type(req, "text/plain");

    if (log_lock == NULL)
    {
        return httpd_resp_sendstr(req, "0\n");
    }

    xSemaphoreTake(log_lock, portMAX_DELAY);
    uint32_t newest = log_next;
    xSemaphoreGive(log_lock);

    // If the phone has been away a while, the lines it missed are already
    // overwritten. Start from the oldest line we still have.
    uint32_t oldest = (newest > LOG_LINES) ? (newest - LOG_LINES) : 0;
    if (since < oldest)
    {
        since = oldest;
    }

    char head[16];
    snprintf(head, sizeof(head), "%u\n", (unsigned)newest);
    httpd_resp_sendstr_chunk(req, head);

    // Copy each line out under the lock, then send it with the lock released,
    // so a slow network never stalls the speech task's logging.
    for (uint32_t s = since; s < newest; s++)
    {
        char line[LOG_LEN];
        xSemaphoreTake(log_lock, portMAX_DELAY);
        snprintf(line, sizeof(line), "%s", log_ring[s % LOG_LINES]);
        xSemaphoreGive(log_lock);

        httpd_resp_sendstr_chunk(req, line);
        httpd_resp_sendstr_chunk(req, "\n");
    }

    return httpd_resp_sendstr_chunk(req, NULL); // NULL = end of response
}

// ---------------------------------------------------------------------------
// The web page
// ---------------------------------------------------------------------------

// main.c already creates this queue and the servo task already reads from it.
// "extern" means: this variable lives in another file, just let me use it.
extern QueueHandle_t servo_cmd_queue;

// The whole phone UI, stored as one long text string in flash.
// Written with single quotes inside so we don't have to escape double quotes.
static const char INDEX_HTML[] =
    "<!DOCTYPE html><html><head>"
    "<meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no'>"
    "<meta name='apple-mobile-web-app-capable' content='yes'>"
    "<meta name='apple-mobile-web-app-status-bar-style' content='black-translucent'>"
    "<title>Pet Dog</title><style>"
    "*{box-sizing:border-box}"
    // max-width keeps the buttons a sane size on a laptop or tablet screen;
    // margin:0 auto centres the whole panel. On a phone it changes nothing.
    "body{margin:0 auto;padding:16px;max-width:520px;background:#111;color:#eee;"
    "font:16px -apple-system,system-ui,sans-serif}"
    "h1{font-size:20px;text-align:center;margin:6px 0 14px}"
    "h2{font-size:13px;text-transform:uppercase;letter-spacing:.08em;color:#888;"
    "margin:20px 0 8px}"
    ".g{display:grid;grid-template-columns:1fr 1fr;gap:12px}"
    ".g3{display:grid;grid-template-columns:1fr 1fr 1fr;gap:9px}"
    "button{padding:24px 8px;font-size:17px;font-weight:600;border:0;border-radius:14px;"
    "background:#2a6df4;color:#fff;-webkit-tap-highlight-color:transparent}"
    "button:active{background:#1b4fbf;transform:scale(.97)}"
    ".g3 button{padding:18px 4px;font-size:14px;background:#7a3fd0}"
    ".g3 button:active{background:#5a2ba0}"
    ".ctl{display:grid;grid-template-columns:1fr 1fr 1fr;gap:9px;margin-top:9px}"
    ".ctl button{padding:16px 4px;font-size:20px;background:#3a3a44}"
    ".ctl button:active{background:#26262e}"
    "#stopb{background:#c03a3a}"
    "#stopb:active{background:#8f2a2a}"
    "#testb{width:100%;margin-top:9px;padding:14px;font-size:14px;background:#a86a12}"
    "#testb:active{background:#7d4f0d}"
    ".vol{display:flex;align-items:center;gap:10px;margin-top:14px}"
    ".vol input{flex:1}"
    ".vol span{font:13px ui-monospace,monospace;color:#aaa;min-width:44px;text-align:right}"
    "#s{margin-top:14px;text-align:center;color:#7ec97e;min-height:22px}"
    "#l{margin-top:10px;padding:10px;height:40vh;overflow:auto;background:#000;"
    "border-radius:10px;font:12px ui-monospace,Menlo,monospace;color:#9fe89f;"
    "white-space:pre-wrap;word-break:break-word}"
    "</style></head><body>"
    "<h1>&#128054; Pet Dog</h1>"
    "<h2>Tricks</h2>"
    "<div class='g'>"
    "<button onclick='go(0)'>Good boy</button>"
    "<button onclick='go(1)'>Sit down</button>"
    "<button onclick='go(2)'>Lie down</button>"
    "<button onclick='go(3)'>Stretch</button>"
    "<button onclick='go(4)'>Come here</button>"
    "<button onclick='go(5)'>Dance</button>"
    "</div>"
    // Rename these 5 labels to whatever you put in folders 01..05.
    "<h2>Music</h2>"
    "<div class='g3'>"
    "<button onclick='mus(1)'>1 Upbeat</button>"
    "<button onclick='mus(2)'>2 Calm</button>"
    "<button onclick='mus(3)'>3 Silly</button>"
    "<button onclick='mus(4)'>4 Epic</button>"
    "<button onclick='mus(5)'>5 Lo-fi</button>"
    "</div>"
    "<div class='ctl'>"
    "<button onclick='prv()'>&#9198;</button>"
    "<button id='stopb' onclick='hush()'>&#9209;</button>"
    "<button onclick='nxt()'>&#9197;</button>"
    "</div>"
    "<button id='testb' onclick='tst()'>&#128295; TEST sound (folder-free)</button>"
    "<div class='vol'>&#128266;"
    "<input id='v' type='range' min='0' max='30' value='18' onchange='vol(this.value)'>"
    "<span id='vt'>18/30</span></div>"
    "<div id='s'>ready</div>"
    "<pre id='l'>connecting...</pre>"
    "<script>"
    "var S=document.getElementById('s'),L=document.getElementById('l'),seq=0,first=1;"
    // One helper for every button: call a URL, show whatever it replies.
    "function hit(u){S.textContent='...';"
    "fetch(u).then(function(r){return r.text()})"
    ".then(function(t){S.textContent=t})"
    ".catch(function(){S.textContent='connection lost'})}"
    "function go(i){hit('/cmd?id='+i)}"
    "function mus(f){hit('/music?f='+f)}"
    "function hush(){hit('/stop')}"
    "function nxt(){hit('/next')}"
    "function prv(){hit('/prev')}"
    "function tst(){hit('/test')}"
    "function vol(v){document.getElementById('vt').textContent=v+'/30';hit('/vol?v='+v)}"
    // Ask the dog for any log lines we have not seen, then schedule the next ask.
    "function poll(){fetch('/log?since='+seq).then(function(r){return r.text()})"
    ".then(function(t){var p=t.split('\\n'),n=parseInt(p[0],10);"
    "if(isNaN(n))return;"
    "if(first){L.textContent='';first=0}"
    "for(var k=1;k<p.length;k++){if(p[k])add(p[k])}seq=n})"
    ".catch(function(){}).then(function(){setTimeout(poll,400)})}"
    // Append a line, keep the last 80, and stay scrolled to the bottom.
    "function add(x){L.textContent+=x+'\\n';"
    "var a=L.textContent.split('\\n');"
    "if(a.length>80){L.textContent=a.slice(a.length-80).join('\\n')}"
    "L.scrollTop=L.scrollHeight}"
    "poll();"
    "</script></body></html>";

// Someone opened http://192.168.4.1/ — send them the page.
static esp_err_t root_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

// Pull one number out of a URL like /cmd?id=4 — returns fallback if absent.
static int query_int(httpd_req_t *req, const char *key, int fallback)
{
    char query[48];
    char value[16];

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, key, value, sizeof(value)) == ESP_OK)
    {
        return atoi(value);
    }
    return fallback;
}

// A button was tapped: the page requested /cmd?id=N
static esp_err_t cmd_get_handler(httpd_req_t *req)
{
    int id = query_int(req, "id", -1);

    if (id < 0 || id > 5)
    {
        ESP_LOGW(TAG, "bad button id in request");
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "bad id");
    }

    // This is the exact same two lines the voice path uses, so the servo task
    // cannot tell a tap apart from a spoken command.
    if (xQueueSend(servo_cmd_queue, &id, 0) != pdTRUE)
    {
        ESP_LOGW(TAG, "queue full, dropped button %d", id);
        return httpd_resp_sendstr(req, "busy - still moving");
    }

    ESP_LOGI(TAG, "button -> command %d", id);
    webui_log("button: command %d", id);

    char msg[32];
    snprintf(msg, sizeof(msg), "sent command %d", id);
    return httpd_resp_sendstr(req, msg);
}

// /music?f=1..5  — loop everything in that folder. With one long MP3 per
// folder that means "play this mix on repeat".
static esp_err_t music_get_handler(httpd_req_t *req)
{
    int folder = query_int(req, "f", -1);

    if (folder < 1 || folder > 5)
    {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "bad folder");
    }

    dfplayer_loop_folder((uint8_t)folder);
    ESP_LOGI(TAG, "music -> folder %02d", folder);
    webui_log("music: playlist %d looping", folder);

    char msg[32];
    snprintf(msg, sizeof(msg), "playing playlist %d", folder);
    return httpd_resp_sendstr(req, msg);
}

// /stop — silence the music (leg animations are unaffected)
static esp_err_t stop_get_handler(httpd_req_t *req)
{
    dfplayer_stop();
    ESP_LOGI(TAG, "music stop");
    webui_log("music: stopped");
    return httpd_resp_sendstr(req, "stopped");
}

// /test — diagnostic. Re-selects the SD card, turns the volume well up, and
// plays the first file on the card with command 0x03, which ignores folders.
// If this makes noise but the playlist buttons do not, the module is fine and
// the problem is folder addressing rather than wiring.
static esp_err_t test_get_handler(httpd_req_t *req)
{
    dfplayer_set_volume(25);
    dfplayer_play_track(1);
    ESP_LOGI(TAG, "TEST: volume 25, play card track 1 (cmd 0x03, no folders)");
    webui_log("test: vol 25 + play track 1 (folder-free)");
    return httpd_resp_sendstr(req, "test: vol 25, playing card track 1");
}

// /next and /prev — step through the tracks in the folder that is playing
static esp_err_t next_get_handler(httpd_req_t *req)
{
    dfplayer_next();
    webui_log("music: next track");
    return httpd_resp_sendstr(req, "next track");
}

static esp_err_t prev_get_handler(httpd_req_t *req)
{
    dfplayer_prev();
    webui_log("music: previous track");
    return httpd_resp_sendstr(req, "previous track");
}

// /vol?v=0..30
static esp_err_t vol_get_handler(httpd_req_t *req)
{
    int v = query_int(req, "v", -1);

    if (v < 0 || v > 30)
    {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "bad volume");
    }

    dfplayer_set_volume((uint8_t)v);
    webui_log("volume: %d/30", v);

    char msg[24];
    snprintf(msg, sizeof(msg), "volume %d", v);
    return httpd_resp_sendstr(req, msg);
}

// Register one GET URL, shouting if it fails. The default httpd config only
// allows 8 handlers; exceeding it returns an error that is easy to miss, which
// shows up later as "Nothing matches the given URI" on the last URL added.
static void register_uri(httpd_handle_t server, const char *uri,
                         esp_err_t (*handler)(httpd_req_t *))
{
    httpd_uri_t def = {.uri = uri, .method = HTTP_GET, .handler = handler};
    esp_err_t err = httpd_register_uri_handler(server, &def);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "FAILED to register %s: %s", uri, esp_err_to_name(err));
    }
}

// Start the web server and tell it about our URLs.
static void start_webserver(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.lru_purge_enable = true; // drop the oldest connection if we run out
    config.stack_size = 6144;       // a little headroom for the log handler
    config.max_uri_handlers = 16;   // default is only 8 — we have 9 and counting

    httpd_handle_t server = NULL;
    esp_err_t err = httpd_start(&server, &config);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "httpd_start failed: %s — buttons unavailable", esp_err_to_name(err));
        return;
    }

    register_uri(server, "/", root_get_handler);
    register_uri(server, "/cmd", cmd_get_handler);
    register_uri(server, "/log", log_get_handler);
    register_uri(server, "/music", music_get_handler);
    register_uri(server, "/stop", stop_get_handler);
    register_uri(server, "/vol", vol_get_handler);
    register_uri(server, "/next", next_get_handler);
    register_uri(server, "/prev", prev_get_handler);
    register_uri(server, "/test", test_get_handler);

    ESP_LOGI(TAG, "web server running — open http://192.168.4.1 on your phone");
}

// ---------------------------------------------------------------------------
// WiFi
// ---------------------------------------------------------------------------

// The WiFi driver calls this whenever something notable happens.
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_id == WIFI_EVENT_AP_STACONNECTED)
    {
        wifi_event_ap_staconnected_t *e = (wifi_event_ap_staconnected_t *)event_data;
        ESP_LOGI(TAG, "phone joined  MAC=%02x:%02x:%02x:%02x:%02x:%02x",
                 e->mac[0], e->mac[1], e->mac[2], e->mac[3], e->mac[4], e->mac[5]);
    }
    else if (event_id == WIFI_EVENT_AP_STADISCONNECTED)
    {
        ESP_LOGI(TAG, "phone left");
    }
}

void petdog_wifi_start(void)
{
    // Create the log mutex first so webui_log() starts working immediately.
    log_lock = xSemaphoreCreateMutex();
    if (log_lock == NULL)
    {
        ESP_LOGE(TAG, "could not create log mutex — phone log will stay empty");
    }

    log_free_ram("before WiFi");

    // 1. NVS — the WiFi driver keeps radio calibration data here.
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_LOGW(TAG, "NVS needs erasing, doing that now");
        if (nvs_flash_erase() != ESP_OK)
        {
            ESP_LOGE(TAG, "nvs_flash_erase failed — no WiFi this boot");
            return;
        }
        err = nvs_flash_init();
    }
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "nvs_flash_init failed: %s — no WiFi this boot", esp_err_to_name(err));
        return;
    }

    // 2. Network plumbing. These two are harmless if something already ran them,
    //    so treat "already done" (ESP_ERR_INVALID_STATE) as success.
    err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
    {
        ESP_LOGE(TAG, "esp_netif_init failed: %s", esp_err_to_name(err));
        return;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
    {
        ESP_LOGE(TAG, "esp_event_loop_create_default failed: %s", esp_err_to_name(err));
        return;
    }

    if (esp_netif_create_default_wifi_ap() == NULL)
    {
        ESP_LOGE(TAG, "esp_netif_create_default_wifi_ap returned NULL (out of RAM?)");
        return;
    }

    // 3. Start the WiFi driver. This is the step most likely to fail on RAM.
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    TRY(esp_wifi_init(&cfg));

    TRY(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));

    // 4. Describe the network we want to create.
    wifi_config_t wifi_config = {
        .ap = {
            .ssid = AP_SSID,
            .ssid_len = strlen(AP_SSID),
            .channel = AP_CHANNEL,
            .password = AP_PASSWORD,
            .max_connection = AP_MAX_CONN,
            .authmode = WIFI_AUTH_WPA2_PSK,
        },
    };

    TRY(esp_wifi_set_mode(WIFI_MODE_AP));
    TRY(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    TRY(esp_wifi_start());

    log_free_ram("after WiFi");
    ESP_LOGI(TAG, "AP up: SSID '%s'  password '%s'  ->  http://192.168.4.1",
             AP_SSID, AP_PASSWORD);

    // 5. Now that the network exists, serve the button page on it.
    start_webserver();
}
