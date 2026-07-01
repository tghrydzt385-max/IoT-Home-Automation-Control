/* =============================================================================
 *  ESP32_Gateway.ino
 *  -----------------------------------------------------------------------------
 *  Smart Home Controller — ESP32 gateway firmware (Arduino IDE compatible)
 *
 *  TARGET:        ESP32 (any DevKit, WROOM-32 / WROVER / DevKitC)
 *  ARDUINO CORE:  espressif/arduino-esp32 v2.x or v3.x
 *
 *  HOW TO BUILD IN ARDUINO IDE:
 *    1. File → Preferences → Additional Boards Manager URLs:
 *         https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
 *    2. Tools → Board → Boards Manager → search "esp32" → Install
 *    3. Tools → Board → ESP32 Arduino → "ESP32 Dev Module"
 *    4. Library Manager → install:
 *         - "PubSubClient" by Nick O'Leary
 *       Preferences is built into the ESP32 core (no install needed).
 *    5. Edit the credential block below.
 *    6. Sketch → Upload.
 *
 *  FUNCTION:
 *    - WiFi station, auto-reconnect, hostname = DEVICE_ID
 *    - MQTT client, auto-reconnect, LWT availability, retained state topics
 *    - Home Assistant MQTT-discovery (32 switches auto-appear in HA UI)
 *    - Persists relay states to NVS via Preferences; on boot, replays them
 *      to the ATmega128 so physical state matches stored state
 *    - Framed UART protocol with XOR checksum, retries up to 3× on missing ACK
 *    - Non-blocking; loop() never delays for more than a few ms
 *    - Task watchdog enabled
 *
 *  WIRING (ESP32 ↔ ATmega128):
 *    ESP32 GPIO17 (TX2)  →  ATmega128 PE0/RXD0 (chip pin 2)  via level shifter
 *    ESP32 GPIO16 (RX2)  ←  ATmega128 PE1/TXD0 (chip pin 3)  via level shifter
 *    GND ↔ GND
 *
 *  VOLTAGE NOTE:
 *    ATmega128 runs at 5 V. ESP32 GPIO is 3.3 V and is NOT 5 V-tolerant.
 *    Use a bidirectional level shifter (TXS0108E or BSS138-based) on BOTH
 *    UART lines. A simple resistor divider on the AVR→ESP32 line works for
 *    low baud rates but a real shifter is recommended for 115200.
 *
 *  EXAMPLE MQTT TRAFFIC (replace device id as needed):
 *    HA → ESP:  smarthome/smarthome_ctrl_01/relay/1/set      payload: ON
 *    ESP → HA:  smarthome/smarthome_ctrl_01/relay/1/state    payload: ON  (retained)
 *    ESP → HA:  smarthome/smarthome_ctrl_01/availability     payload: online (retained, LWT=offline)
 *    ESP → HA:  homeassistant/switch/smarthome_ctrl_01/relay_1/config   (HA discovery)
 *
 *    Quick mosquitto test:
 *      mosquitto_pub -h 192.168.1.10 -u user -P pw \
 *        -t smarthome/smarthome_ctrl_01/relay/1/set -m ON
 *      mosquitto_sub -h 192.168.1.10 -u user -P pw \
 *        -t 'smarthome/smarthome_ctrl_01/#' -v
 * ===========================================================================*/

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include <esp_task_wdt.h>

/* ============================================================================
 *  SECTION 1 — USER CONFIGURATION  (edit these for your network)
 * ==========================================================================*/

#define FW_VERSION              "1.0.0"
#define DEVICE_ID               "smarthome_ctrl_01"
#define DEVICE_NAME             "Smart Home Controller"

/* WiFi credentials */
#define WIFI_SSID               "Hatemhome"
#define WIFI_PASSWORD           "sono761510"

/* MQTT broker */
#define MQTT_BROKER             "192.168.100.56"
#define MQTT_PORT               1883
#define MQTT_USER               "user"
#define MQTT_PASS               "passwd"

/* ============================================================================
 *  SECTION 2 — TUNABLES  (defaults are sensible; change if needed)
 * ==========================================================================*/

#define WIFI_RECONNECT_MS       5000UL
#define MQTT_RECONNECT_MS       5000UL
#define MQTT_KEEPALIVE_S        30
#define MQTT_BUFFER_SIZE        1024

/* UART2 to ATmega128 */
#define UART_LINK_BAUD          115200UL
#define UART_LINK_RX_PIN        16
#define UART_LINK_TX_PIN        17

/* Protocol */
#define FRAME_STX               0x02
#define FRAME_ETX               0x03
#define FRAME_LF                0x0A
#define FRAME_MAX_PAYLOAD       64

#define RELAY_COUNT             32
#define RELAY_ID_MIN            1
#define RELAY_ID_MAX            RELAY_COUNT

/* Retry policy for SET commands awaiting ACK */
#define ACK_TIMEOUT_MS          250UL
#define MAX_RETRIES             3

/* NVS storage */
#define NVS_NAMESPACE           "smarthome"
#define NVS_KEY_STATES          "states"
#define NVS_SAVE_DEBOUNCE_MS    1500UL

/* Watchdog */
#define WDT_TIMEOUT_S           30

/* MQTT topic templates */
#define MQTT_BASE               "smarthome/" DEVICE_ID
#define MQTT_AVAILABILITY       MQTT_BASE "/availability"
#define MQTT_CMD_SUB            MQTT_BASE "/relay/+/set"

/* ============================================================================
 *  SECTION 3 — GLOBAL STATE
 * ==========================================================================*/

WiFiClient    g_wifi_client;
PubSubClient  g_mqtt(g_wifi_client);
HardwareSerial g_link(2);       /* Serial2 — UART to ATmega128 */
Preferences   g_prefs;

static uint32_t g_state_bitmap        = 0;
static uint32_t g_state_dirty_since   = 0;
static bool     g_state_dirty         = false;
static bool     g_initial_sync_done   = false;

static uint32_t g_wifi_last_attempt   = 0;
static uint32_t g_mqtt_last_attempt   = 0;
static uint32_t g_last_heartbeat_ms   = 0;

/* Pending SET tracking (1-indexed; slot 0 unused). */
struct PendingCmd {
    bool     active;
    bool     target;
    uint32_t sent_ms;
    uint8_t  tries;
};
static PendingCmd g_pending[RELAY_COUNT + 1];

/* UART receive decoder state. */
enum RxState { RX_WAIT_STX, RX_BODY, RX_WAIT_LF };
static uint8_t  g_rx_state = RX_WAIT_STX;
static char     g_rx_buf[FRAME_MAX_PAYLOAD + 1];
static uint8_t  g_rx_len   = 0;

/* ============================================================================
 *  SECTION 4 — DEBUG HELPERS
 * ==========================================================================*/

#define LOGI(tag, fmt, ...) Serial.printf("[I][%s] " fmt "\n", tag, ##__VA_ARGS__)
#define LOGW(tag, fmt, ...) Serial.printf("[W][%s] " fmt "\n", tag, ##__VA_ARGS__)
#define LOGE(tag, fmt, ...) Serial.printf("[E][%s] " fmt "\n", tag, ##__VA_ARGS__)

/* ============================================================================
 *  SECTION 5 — UART PROTOCOL
 * ==========================================================================*/

static uint8_t proto_xor(const char* s, size_t n) {
    uint8_t c = 0;
    for (size_t i = 0; i < n; i++) c ^= (uint8_t)s[i];
    return c;
}

/* Send a framed message. body = payload without trailing checksum. */
static void proto_send(const char* body) {
    char with_sep[FRAME_MAX_PAYLOAD];
    int n = snprintf(with_sep, sizeof(with_sep), "%s:", body);
    if (n <= 0 || (size_t)n >= sizeof(with_sep)) return;
    uint8_t chk = proto_xor(with_sep, (size_t)n);

    g_link.write((uint8_t)FRAME_STX);
    g_link.write((const uint8_t*)with_sep, (size_t)n);
    char hex[3];
    snprintf(hex, sizeof(hex), "%02X", chk);
    g_link.write((const uint8_t*)hex, 2);
    g_link.write((uint8_t)FRAME_ETX);
    g_link.write((uint8_t)FRAME_LF);
}

static void send_set(uint8_t id, bool on) {
    char body[24];
    snprintf(body, sizeof(body), "SET:%02u:%u", id, on ? 1 : 0);
    proto_send(body);
}

static void send_all(bool on) {
    char body[16];
    snprintf(body, sizeof(body), "ALL:%u", on ? 1 : 0);
    proto_send(body);
}

static void send_ping() { proto_send("PING"); }

static void proto_decoder_reset() {
    g_rx_state = RX_WAIT_STX;
    g_rx_len   = 0;
}

/* ============================================================================
 *  SECTION 6 — RELAY STATE / NVS PERSISTENCE
 * ==========================================================================*/

static inline bool valid_id(uint8_t id) {
    return id >= RELAY_ID_MIN && id <= RELAY_ID_MAX;
}

static bool relay_get(uint8_t id) {
    if (!valid_id(id)) return false;
    return (g_state_bitmap >> (id - 1)) & 1U;
}

/* MQTT publish helper — forward-declared, defined in section 7. */
static void mqtt_publish_state(uint8_t id, bool on);

/* Update internal state on confirmed ACK / STATE from ATmega. */
static void on_confirmed(uint8_t id, bool state) {
    if (!valid_id(id)) return;
    bool prev = (g_state_bitmap >> (id - 1)) & 1U;
    if (state) g_state_bitmap |=  ((uint32_t)1 << (id - 1));
    else       g_state_bitmap &= ~((uint32_t)1 << (id - 1));

    if (prev != state) {
        g_state_dirty       = true;
        g_state_dirty_since = millis();
        mqtt_publish_state(id, state);
    }
    if (g_pending[id].active && g_pending[id].target == state) {
        g_pending[id].active = false;
    }
    LOGI("RELAY", "confirmed %u = %u", id, state ? 1 : 0);
}

static void request_set(uint8_t id, bool on) {
    if (!valid_id(id)) return;
    g_pending[id].active  = true;
    g_pending[id].target  = on;
    g_pending[id].sent_ms = millis();
    g_pending[id].tries   = 1;
    send_set(id, on);
    LOGI("RELAY", "SET %u -> %u", id, on ? 1 : 0);
}

static void persist_states_now() {
    g_prefs.putUInt(NVS_KEY_STATES, g_state_bitmap);
    g_state_dirty = false;
    LOGI("NVS", "saved states 0x%08X", (unsigned)g_state_bitmap);
}

/* Drive retries and debounced NVS save. */
static void relay_manager_tick() {
    uint32_t now = millis();
    for (uint8_t id = RELAY_ID_MIN; id <= RELAY_ID_MAX; id++) {
        PendingCmd& p = g_pending[id];
        if (!p.active) continue;
        if ((uint32_t)(now - p.sent_ms) < ACK_TIMEOUT_MS) continue;
        if (p.tries >= MAX_RETRIES) {
            LOGW("RELAY", "relay %u timed out after %u tries", id, p.tries);
            p.active = false;
            continue;
        }
        p.tries++;
        p.sent_ms = now;
        send_set(id, p.target);
        LOGW("RELAY", "retry %u for relay %u -> %u", p.tries, id, p.target ? 1 : 0);
    }
    if (g_state_dirty && (uint32_t)(now - g_state_dirty_since) > NVS_SAVE_DEBOUNCE_MS) {
        persist_states_now();
    }
}

/* On startup, replay every relay's persisted state to the ATmega. */
static void restore_states_to_atmega() {
    LOGI("BOOT", "restoring %u relays to ATmega128", RELAY_COUNT);
    for (uint8_t id = RELAY_ID_MIN; id <= RELAY_ID_MAX; id++) {
        bool on = (g_state_bitmap >> (id - 1)) & 1U;
        g_pending[id].active  = true;
        g_pending[id].target  = on;
        g_pending[id].sent_ms = millis();
        g_pending[id].tries   = 1;
        send_set(id, on);
        delay(5);   /* gentle pacing so the AVR side can drain its RX */
    }
}

/* ============================================================================
 *  SECTION 7 — MQTT HANDLER
 * ==========================================================================*/

static void topic_cmd(uint8_t id, char* out, size_t n) {
    snprintf(out, n, MQTT_BASE "/relay/%u/set", id);
}
static void topic_state(uint8_t id, char* out, size_t n) {
    snprintf(out, n, MQTT_BASE "/relay/%u/state", id);
}

static void mqtt_publish_state(uint8_t id, bool on) {
    if (!g_mqtt.connected()) return;
    char t[96];
    topic_state(id, t, sizeof(t));
    g_mqtt.publish(t, on ? "ON" : "OFF", /*retained=*/true);
}

static void mqtt_callback(char* topic, byte* payload, unsigned int len) {
    /* Topic: smarthome/<id>/relay/<N>/set */
    const char* p = strstr(topic, "/relay/");
    if (!p) return;
    p += 7;
    int id = atoi(p);
    if (id < RELAY_ID_MIN || id > RELAY_ID_MAX) {
        LOGW("MQTT", "bad relay id in topic %s", topic);
        return;
    }
    char buf[8] = {0};
    size_t cp = len < sizeof(buf) - 1 ? len : sizeof(buf) - 1;
    memcpy(buf, payload, cp);
    for (size_t i = 0; i < cp; i++) buf[i] = (char)toupper((int)buf[i]);

    bool on;
    if      (!strcmp(buf, "ON")  || !strcmp(buf, "1")) on = true;
    else if (!strcmp(buf, "OFF") || !strcmp(buf, "0")) on = false;
    else { LOGW("MQTT", "bad payload %s", buf); return; }

    LOGI("MQTT", "cmd relay %d -> %s", id, on ? "ON" : "OFF");
    request_set((uint8_t)id, on);
}

static void mqtt_publish_discovery() {
    char topic[160];
    char payload[512];
    char cmd_t[96], stat_t[96];

    for (uint8_t id = RELAY_ID_MIN; id <= RELAY_ID_MAX; id++) {
        topic_cmd(id,   cmd_t,  sizeof(cmd_t));
        topic_state(id, stat_t, sizeof(stat_t));

        snprintf(topic, sizeof(topic),
                 "homeassistant/switch/%s/relay_%u/config", DEVICE_ID, id);

        snprintf(payload, sizeof(payload),
                 "{\"name\":\"Relay %u\","
                 "\"uniq_id\":\"%s_r%u\","
                 "\"cmd_t\":\"%s\","
                 "\"stat_t\":\"%s\","
                 "\"pl_on\":\"ON\",\"pl_off\":\"OFF\","
                 "\"avty_t\":\"%s\","
                 "\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\","
                 "\"dev\":{\"ids\":[\"%s\"],\"name\":\"%s\","
                 "\"mf\":\"Custom\",\"mdl\":\"ESP32+ATmega128\",\"sw\":\"%s\"}}",
                 id, DEVICE_ID, id, cmd_t, stat_t,
                 MQTT_AVAILABILITY, DEVICE_ID, DEVICE_NAME, FW_VERSION);

        g_mqtt.publish(topic, payload, /*retained=*/true);
        delay(5);
    }
    LOGI("MQTT", "discovery published for %u relays", RELAY_COUNT);
}

static bool mqtt_try_connect() {
    LOGI("MQTT", "connecting to %s:%u", MQTT_BROKER, MQTT_PORT);
    bool ok = g_mqtt.connect(DEVICE_ID, MQTT_USER, MQTT_PASS,
                             MQTT_AVAILABILITY, 0, true, "offline");
    if (!ok) {
        LOGW("MQTT", "connect failed rc=%d", g_mqtt.state());
        return false;
    }
    g_mqtt.publish(MQTT_AVAILABILITY, "online", true);
    g_mqtt.subscribe(MQTT_CMD_SUB, 1);
    LOGI("MQTT", "subscribed %s", MQTT_CMD_SUB);
    mqtt_publish_discovery();
    for (uint8_t id = RELAY_ID_MIN; id <= RELAY_ID_MAX; id++) {
        mqtt_publish_state(id, relay_get(id));
    }
    return true;
}

/* ============================================================================
 *  SECTION 8 — WIFI
 * ==========================================================================*/

static void wifi_event(WiFiEvent_t event) {
    switch (event) {
        case ARDUINO_EVENT_WIFI_STA_GOT_IP:
            LOGI("WIFI", "got IP %s", WiFi.localIP().toString().c_str());
            break;
        case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
            LOGW("WIFI", "disconnected");
            break;
        default: break;
    }
}

static void wifi_begin() {
    WiFi.onEvent(wifi_event);
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.persistent(false);
    WiFi.setHostname(DEVICE_ID);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    LOGI("WIFI", "connecting to %s", WIFI_SSID);
}

static void wifi_ensure() {
    if (WiFi.status() == WL_CONNECTED) return;
    uint32_t now = millis();
    if ((uint32_t)(now - g_wifi_last_attempt) < WIFI_RECONNECT_MS) return;
    g_wifi_last_attempt = now;
    LOGW("WIFI", "reconnecting...");
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

/* ============================================================================
 *  SECTION 9 — UART RECEIVE / FRAME HANDLER
 * ==========================================================================*/

static void handle_frame(const char* payload) {
    /* Verify checksum (last field is hex). */
    const char* last = strrchr(payload, ':');
    if (!last) return;
    size_t prefix_len = (size_t)(last - payload) + 1;
    const char* chk_str = last + 1;
    if (strlen(chk_str) != 2) return;
    char* endp;
    long got = strtol(chk_str, &endp, 16);
    if (*endp != '\0') return;
    if ((uint8_t)got != proto_xor(payload, prefix_len)) {
        LOGW("UART", "checksum fail");
        return;
    }

    /* Tokenize prefix (without trailing ':'). */
    char work[FRAME_MAX_PAYLOAD];
    if (prefix_len - 1 >= sizeof(work)) return;
    memcpy(work, payload, prefix_len - 1);
    work[prefix_len - 1] = '\0';

    char* save = NULL;
    char* tok  = strtok_r(work, ":", &save);
    if (!tok) return;

    if (strcmp(tok, "ACK") == 0 || strcmp(tok, "STATE") == 0) {
        char* a = strtok_r(NULL, ":", &save);
        char* b = strtok_r(NULL, ":", &save);
        if (!a || !b) return;
        int id = atoi(a);
        int st = atoi(b);
        if (id < RELAY_ID_MIN || id > RELAY_ID_MAX) return;
        if (st != 0 && st != 1) return;
        on_confirmed((uint8_t)id, st != 0);

    } else if (strcmp(tok, "NACK") == 0) {
        char* r = strtok_r(NULL, ":", &save);
        LOGW("UART", "NACK from ATmega: %s", r ? r : "?");
        /* BOOT means the AVR reset — re-sync states. */
        if (r && strcmp(r, "BOOT") == 0) {
            g_initial_sync_done = false;
        }

    } else if (strcmp(tok, "PONG") == 0) {
        /* link is alive */
    }
}

static void uart_pump() {
    while (g_link.available() > 0) {
        uint8_t b = (uint8_t)g_link.read();
        switch (g_rx_state) {
            case RX_WAIT_STX:
                if (b == FRAME_STX) { g_rx_len = 0; g_rx_state = RX_BODY; }
                break;
            case RX_BODY:
                if (b == FRAME_ETX) {
                    g_rx_buf[g_rx_len] = '\0';
                    g_rx_state = RX_WAIT_LF;
                } else if (b == FRAME_STX) {
                    g_rx_len = 0;
                } else if (g_rx_len >= FRAME_MAX_PAYLOAD) {
                    proto_decoder_reset();
                } else {
                    g_rx_buf[g_rx_len++] = (char)b;
                }
                break;
            case RX_WAIT_LF:
                if (b == FRAME_LF) handle_frame(g_rx_buf);
                proto_decoder_reset();
                break;
        }
    }
}

/* ============================================================================
 *  SECTION 10 — HOUSEKEEPING (heartbeat ping, diagnostics)
 * ==========================================================================*/

static void housekeeping() {
    uint32_t now = millis();
    if ((uint32_t)(now - g_last_heartbeat_ms) > 10000UL) {
        g_last_heartbeat_ms = now;
        send_ping();
        LOGI("HK", "heap=%u wifi=%d mqtt=%d states=0x%08X",
             (unsigned)ESP.getFreeHeap(),
             WiFi.status() == WL_CONNECTED,
             g_mqtt.connected(),
             (unsigned)g_state_bitmap);
    }
}

/* ============================================================================
 *  SECTION 11 — ARDUINO ENTRYPOINTS
 * ==========================================================================*/

void setup() {
    Serial.begin(115200);
    delay(50);
    LOGI("BOOT", "ESP32 Gateway v%s starting", FW_VERSION);

    /* Initialize UART2 with custom pins. */
    g_link.begin(UART_LINK_BAUD, SERIAL_8N1, UART_LINK_RX_PIN, UART_LINK_TX_PIN);
    proto_decoder_reset();
    memset(g_pending, 0, sizeof(g_pending));

    /* Restore relay bitmap from NVS. */
    g_prefs.begin(NVS_NAMESPACE, /*readOnly=*/false);
    g_state_bitmap = g_prefs.getUInt(NVS_KEY_STATES, 0);
    LOGI("NVS", "loaded states 0x%08X", (unsigned)g_state_bitmap);

    /* MQTT setup (does not connect yet). */
    g_mqtt.setServer(MQTT_BROKER, MQTT_PORT);
    g_mqtt.setCallback(mqtt_callback);
    g_mqtt.setKeepAlive(MQTT_KEEPALIVE_S);
    g_mqtt.setBufferSize(MQTT_BUFFER_SIZE);

    /* WiFi (async). */
    wifi_begin();

    /* Task watchdog on the loopTask (this very task). */
    esp_task_wdt_config_t wdt_config = {
    .timeout_ms = WDT_TIMEOUT_S * 1000,
    .idle_core_mask = (1 << portNUM_PROCESSORS) - 1,
    .trigger_panic = true
};

esp_task_wdt_init(&wdt_config);
    esp_task_wdt_add(NULL);
}

void loop() {
    /* 1) WiFi auto-reconnect. */
    wifi_ensure();

    /* 2) MQTT loop / auto-reconnect. */
    if (WiFi.status() == WL_CONNECTED) {
        if (!g_mqtt.connected()) {
            uint32_t now = millis();
            if ((uint32_t)(now - g_mqtt_last_attempt) >= MQTT_RECONNECT_MS) {
                g_mqtt_last_attempt = now;
                mqtt_try_connect();
            }
        } else {
            g_mqtt.loop();
        }
    }

    /* 3) UART: drain RX, run retry/persistence ticker. */
    uart_pump();
    relay_manager_tick();

    /* 4) After MQTT is up the first time, replay persisted states to AVR. */
    if (!g_initial_sync_done && g_mqtt.connected()) {
        restore_states_to_atmega();
        g_initial_sync_done = true;
    }

    /* 5) Heartbeat and diagnostics. */
    housekeeping();

    /* 6) Feed task watchdog. */
    esp_task_wdt_reset();

    /* Cooperative yield — non-blocking. */
    delay(2);
}
