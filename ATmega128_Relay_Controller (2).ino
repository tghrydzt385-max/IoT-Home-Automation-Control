/* =============================================================================
 *  ATmega128_Relay_Controller.ino
 *  -----------------------------------------------------------------------------
 *  Smart Home Relay Controller — ATmega128 firmware (Arduino IDE compatible)
 *
 *  TARGET:        ATmega128 @ 16 MHz (external crystal)
 *  CORE:          MegaCore by MCUdude
 *                 https://github.com/MCUdude/MegaCore
 *
 *  HOW TO BUILD IN ARDUINO IDE:
 *    1. File → Preferences → Additional Boards Manager URLs:
 *         https://mcudude.github.io/MegaCore/package_MCUdude_MegaCore_index.json
 *    2. Tools → Board → Boards Manager → search "MegaCore" → Install
 *    3. Tools → Board → MegaCore → ATmega128
 *       Tools → Clock: External 16 MHz
 *       Tools → BOD:   2.7V
 *       Tools → Pinout: AVR pinout (or default)
 *       Tools → Bootloader: No bootloader (if flashing via ISP)
 *    4. Upload using "Sketch → Upload Using Programmer" (USBasp / USBtinyISP)
 *
 *  FUNCTION:
 *    - Receives framed UART commands from ESP32
 *    - Drives 32 relay outputs through optocoupler + transistor stage
 *    - Sends ACK / STATE responses back
 *    - Watchdog-protected non-blocking main loop
 *
 *  UART PROTOCOL (matches ESP32 side exactly):
 *    Frame:  <STX> PAYLOAD <ETX> <LF>
 *    STX = 0x02   ETX = 0x03   LF = 0x0A
 *    PAYLOAD = "TYPE:arg1:arg2:...:CHK"
 *    CHK is XOR of every byte up to and including the ':' before it,
 *    printed as 2 uppercase hex digits.
 *
 *    Examples (bytes between <STX>...<LF> form one frame):
 *      ESP → AVR:   <STX>SET:01:1:48<ETX><LF>     turn relay 1 ON
 *                   <STX>SET:01:0:49<ETX><LF>     turn relay 1 OFF
 *                   <STX>GET:05:65<ETX><LF>       query relay 5
 *                   <STX>ALL:0:6E<ETX><LF>        all relays OFF
 *                   <STX>PING:5C<ETX><LF>         link heartbeat
 *      AVR → ESP:   <STX>ACK:01:1:48<ETX><LF>     confirm 1 is ON
 *                   <STX>STATE:01:1:5A<ETX><LF>   async state push
 *                   <STX>NACK:UNK:1F<ETX><LF>     unknown command
 *                   <STX>PONG:5D<ETX><LF>         heartbeat reply
 *
 *  WIRING (ATmega128 ↔ ESP32):
 *    ATmega128 PE0/RXD0 (chip pin 2)  ←  ESP32 GPIO17 (TX2)  through level shifter
 *    ATmega128 PE1/TXD0 (chip pin 3)  →  ESP32 GPIO16 (RX2)  through level shifter
 *    GND ↔ GND
 *
 *  VOLTAGE NOTE:
 *    ATmega128 typically runs at 5 V.  ESP32 GPIOs are 3.3 V and ARE NOT
 *    5 V-tolerant.  A bidirectional level shifter (TXS0108E, or BSS138-based)
 *    is REQUIRED on both UART lines.  Driving the ESP32 RX pin directly with
 *    5 V will damage it over time.
 *
 *  BAUD RATE:
 *    115200 8N1 is the default — reliable over short clean wiring.
 *    Drop to 57600 for longer runs or noisy environments. Change BAUD_RATE
 *    below AND the matching value on the ESP32 side together.
 * ===========================================================================*/

#include <Arduino.h>
#include <avr/wdt.h>

/* ============================================================================
 *  SECTION 1 — CONFIGURATION
 * ==========================================================================*/

#define FW_VERSION          "1.0.0"
#define BAUD_RATE           115200UL

#define RELAY_COUNT         32
#define RELAY_ID_MIN        1
#define RELAY_ID_MAX        RELAY_COUNT

/* Most opto-isolated relay boards are ACTIVE-LOW (drive input LOW to energize
 * the coil). Set to 1 for those boards; set to 0 for direct active-high
 * transistor stages. */
#define RELAY_ACTIVE_LOW    1

/* Protocol framing constants. */
#define FRAME_STX           0x02
#define FRAME_ETX           0x03
#define FRAME_LF            0x0A
#define FRAME_MAX_PAYLOAD   64

/* Optional onboard LED for diagnostics. Set to 255 to disable. */
#define LED_HEARTBEAT_PIN   255

/* Enable verbose debug prints on a *second* UART (Serial1) if your wiring
 * exposes PD2/PD3. Set to 0 in production. The main UART (Serial) carries
 * binary protocol and must NEVER have human-readable debug mixed into it. */
#define DEBUG_ON_SERIAL1    0

/* ============================================================================
 *  SECTION 2 — RELAY PIN MAP
 *  -----------------------------------------------------------------------------
 *  MegaCore Arduino pin numbers for ATmega128.  Picked to:
 *    - avoid PE0/PE1 (UART0 to ESP32)         → Arduino pins 0, 1
 *    - avoid PB1/PB2/PB3 (ISP programming)    → Arduino pins 9, 10, 11
 *    - avoid PD2/PD3 (UART1 / optional debug) → Arduino pins 20, 21
 *
 *  The array index is (relay_id - 1).  Change these freely — the rest of
 *  the firmware doesn't care which physical pin a relay lives on.
 * ==========================================================================*/

const uint8_t RELAY_PINS[RELAY_COUNT] = {
    /* relay  Arduino pin    AVR port pin (MegaCore "AVR pinout" mapping) */
    /*  1 */  2,    /* PE2 */
    /*  2 */  3,    /* PE3 */
    /*  3 */  4,    /* PE4 */
    /*  4 */  5,    /* PE5 */
    /*  5 */  6,    /* PE6 */
    /*  6 */  7,    /* PE7 */
    /*  7 */  8,    /* PB0 */
    /*  8 */ 12,    /* PB4 */
    /*  9 */ 13,    /* PB5 */
    /* 10 */ 14,    /* PB6 */
    /* 11 */ 15,    /* PB7 */
    /* 12 */ 16,    /* PG3 */
    /* 13 */ 17,    /* PG4 */
    /* 14 */ 18,    /* PD0 */
    /* 15 */ 19,    /* PD1 */
    /* 16 */ 22,    /* PD4 */
    /* 17 */ 23,    /* PD5 */
    /* 18 */ 24,    /* PD6 */
    /* 19 */ 25,    /* PD7 */
    /* 20 */ 26,    /* PG0 */
    /* 21 */ 27,    /* PG1 */
    /* 22 */ 28,    /* PC0 */
    /* 23 */ 29,    /* PC1 */
    /* 24 */ 30,    /* PC2 */
    /* 25 */ 31,    /* PC3 */
    /* 26 */ 32,    /* PC4 */
    /* 27 */ 33,    /* PC5 */
    /* 28 */ 34,    /* PC6 */
    /* 29 */ 35,    /* PC7 */
    /* 30 */ 36,    /* PG2 */
    /* 31 */ 37,    /* PA7 */
    /* 32 */ 38     /* PA6 */
};

/* ============================================================================
 *  SECTION 3 — STATE
 * ==========================================================================*/

/* 32-bit bitmap.  bit (id-1) = 1 means relay <id> is logically ON. */
static uint32_t g_state_bitmap = 0;

/* UART decoder state machine. */
enum RxState { RX_WAIT_STX, RX_BODY, RX_WAIT_LF };
static uint8_t  g_rx_state = RX_WAIT_STX;
static char     g_rx_buf[FRAME_MAX_PAYLOAD + 1];
static uint8_t  g_rx_len   = 0;

/* Heartbeat blink timing. */
static uint32_t g_last_blink_ms = 0;

/* ============================================================================
 *  SECTION 4 — DEBUG MACROS
 * ==========================================================================*/

#if DEBUG_ON_SERIAL1
  #define DBG(...)     Serial1.print(__VA_ARGS__)
  #define DBGLN(...)   Serial1.println(__VA_ARGS__)
#else
  #define DBG(...)     do{}while(0)
  #define DBGLN(...)   do{}while(0)
#endif

/* ============================================================================
 *  SECTION 5 — RELAY DRIVER
 * ==========================================================================*/

/* Translate a logical ON/OFF to the electrical level the pin must drive,
 * accounting for board polarity. */
static inline uint8_t logical_to_electrical(bool on) {
#if RELAY_ACTIVE_LOW
    return on ? LOW : HIGH;
#else
    return on ? HIGH : LOW;
#endif
}

/* Initialize every relay pin as output and force it to logical OFF.
 * Order matters: set the output LEVEL first (so the pin doesn't glitch to
 * the wrong state for one cycle), THEN switch the pin to OUTPUT. */
void relays_init() {
    for (uint8_t i = 0; i < RELAY_COUNT; i++) {
        digitalWrite(RELAY_PINS[i], logical_to_electrical(false));
        pinMode(RELAY_PINS[i], OUTPUT);
        digitalWrite(RELAY_PINS[i], logical_to_electrical(false));
    }
    g_state_bitmap = 0;
}

void relay_set(uint8_t id, bool on) {
    if (id < RELAY_ID_MIN || id > RELAY_ID_MAX) return;
    digitalWrite(RELAY_PINS[id - 1], logical_to_electrical(on));
    if (on) g_state_bitmap |=  ((uint32_t)1 << (id - 1));
    else    g_state_bitmap &= ~((uint32_t)1 << (id - 1));
}

bool relay_get(uint8_t id) {
    if (id < RELAY_ID_MIN || id > RELAY_ID_MAX) return false;
    return (g_state_bitmap >> (id - 1)) & 1U;
}

void relay_all(bool on) {
    for (uint8_t id = RELAY_ID_MIN; id <= RELAY_ID_MAX; id++) {
        relay_set(id, on);
    }
}

/* ============================================================================
 *  SECTION 6 — UART PROTOCOL (encode / decode / send)
 * ==========================================================================*/

/* XOR checksum over n bytes. */
static uint8_t proto_xor(const char* s, uint16_t n) {
    uint8_t c = 0;
    for (uint16_t i = 0; i < n; i++) c ^= (uint8_t)s[i];
    return c;
}

/* Build a framed response and send it on Serial.
 * `body` is the payload WITHOUT the trailing checksum (e.g. "ACK:01:1"). */
static void proto_send(const char* body) {
    char with_sep[FRAME_MAX_PAYLOAD];
    /* Append ':' which is also part of the checksum input. */
    uint16_t n = snprintf(with_sep, sizeof(with_sep), "%s:", body);
    if (n == 0 || n >= sizeof(with_sep)) return;
    uint8_t chk = proto_xor(with_sep, n);

    Serial.write((uint8_t)FRAME_STX);
    Serial.write((const uint8_t*)with_sep, n);

    /* Send checksum as two uppercase hex digits. */
    char hex[3];
    snprintf(hex, sizeof(hex), "%02X", chk);
    Serial.write((const uint8_t*)hex, 2);

    Serial.write((uint8_t)FRAME_ETX);
    Serial.write((uint8_t)FRAME_LF);
}

void send_ack(uint8_t id, bool state) {
    char body[24];
    snprintf(body, sizeof(body), "ACK:%02u:%u", id, state ? 1 : 0);
    proto_send(body);
}

void send_state(uint8_t id, bool state) {
    char body[24];
    snprintf(body, sizeof(body), "STATE:%02u:%u", id, state ? 1 : 0);
    proto_send(body);
}

void send_nack(const char* reason) {
    char body[24];
    snprintf(body, sizeof(body), "NACK:%s", reason ? reason : "ERR");
    proto_send(body);
}

void send_pong() {
    proto_send("PONG");
}

/* Reset the decoder — call on link errors, overflow, or boot. */
static void proto_decoder_reset() {
    g_rx_state = RX_WAIT_STX;
    g_rx_len   = 0;
}

/* ============================================================================
 *  SECTION 7 — COMMAND PARSER + DISPATCH
 *  -----------------------------------------------------------------------------
 *  Called once a complete payload string (null-terminated, w/o STX/ETX) has
 *  been assembled. Verifies checksum, parses fields, runs the action, sends
 *  a response.
 * ==========================================================================*/

static void handle_payload(char* payload) {
    /* Verify checksum. The last ':'-delimited field is the checksum in hex. */
    char* last_colon = strrchr(payload, ':');
    if (!last_colon) { send_nack("FMT"); return; }

    uint16_t prefix_len = (uint16_t)(last_colon - payload) + 1;   /* includes ':' */
    const char* chk_str = last_colon + 1;
    if (strlen(chk_str) != 2) { send_nack("CHK"); return; }

    char* endp;
    long got = strtol(chk_str, &endp, 16);
    if (*endp != '\0') { send_nack("CHK"); return; }
    if ((uint8_t)got != proto_xor(payload, prefix_len)) {
        send_nack("CHK");
        DBGLN(F("bad checksum"));
        return;
    }

    /* Work on a tokenizable copy (without the checksum field). */
    char work[FRAME_MAX_PAYLOAD];
    if (prefix_len - 1 >= sizeof(work)) { send_nack("LEN"); return; }
    memcpy(work, payload, prefix_len - 1);
    work[prefix_len - 1] = '\0';

    /* First token = command type. */
    char* save = NULL;
    char* tok  = strtok_r(work, ":", &save);
    if (!tok) { send_nack("EMP"); return; }

    if (strcmp(tok, "SET") == 0) {
        char* a = strtok_r(NULL, ":", &save);
        char* b = strtok_r(NULL, ":", &save);
        if (!a || !b) { send_nack("ARG"); return; }
        int id = atoi(a);
        int st = atoi(b);
        if (id < RELAY_ID_MIN || id > RELAY_ID_MAX) { send_nack("ID");  return; }
        if (st != 0 && st != 1)                     { send_nack("VAL"); return; }
        relay_set((uint8_t)id, st != 0);
        send_ack((uint8_t)id, relay_get((uint8_t)id));
        DBG(F("SET ")); DBG(id); DBG(F(" -> ")); DBGLN(st);

    } else if (strcmp(tok, "GET") == 0) {
        char* a = strtok_r(NULL, ":", &save);
        if (!a) { send_nack("ARG"); return; }
        int id = atoi(a);
        if (id < RELAY_ID_MIN || id > RELAY_ID_MAX) { send_nack("ID"); return; }
        send_state((uint8_t)id, relay_get((uint8_t)id));

    } else if (strcmp(tok, "ALL") == 0) {
        char* a = strtok_r(NULL, ":", &save);
        if (!a) { send_nack("ARG"); return; }
        int st = atoi(a);
        if (st != 0 && st != 1) { send_nack("VAL"); return; }
        relay_all(st != 0);
        /* Echo every relay state so the ESP32 cache stays in sync. */
        for (uint8_t id = RELAY_ID_MIN; id <= RELAY_ID_MAX; id++) {
            send_state(id, relay_get(id));
        }

    } else if (strcmp(tok, "PING") == 0) {
        send_pong();

    } else {
        send_nack("UNK");
        DBG(F("unknown cmd: ")); DBGLN(tok);
    }
}

/* ============================================================================
 *  SECTION 8 — UART RECEIVE PUMP
 *  -----------------------------------------------------------------------------
 *  Called from loop(). Drains whatever Arduino's Serial RX ring buffer has,
 *  feeds bytes through the framing state machine, and dispatches complete
 *  frames. Never blocks for more than a handful of bytes.
 * ==========================================================================*/

static void uart_pump() {
    while (Serial.available() > 0) {
        uint8_t b = (uint8_t)Serial.read();

        switch (g_rx_state) {
            case RX_WAIT_STX:
                if (b == FRAME_STX) {
                    g_rx_len   = 0;
                    g_rx_state = RX_BODY;
                }
                break;

            case RX_BODY:
                if (b == FRAME_ETX) {
                    g_rx_buf[g_rx_len] = '\0';
                    g_rx_state = RX_WAIT_LF;
                } else if (b == FRAME_STX) {
                    /* stray STX → resync */
                    g_rx_len = 0;
                } else if (g_rx_len >= FRAME_MAX_PAYLOAD) {
                    /* overflow → drop & resync */
                    proto_decoder_reset();
                } else {
                    g_rx_buf[g_rx_len++] = (char)b;
                }
                break;

            case RX_WAIT_LF:
                if (b == FRAME_LF) {
                    handle_payload(g_rx_buf);
                }
                /* whether LF arrived or not, restart the decoder */
                proto_decoder_reset();
                break;
        }
    }
}

/* ============================================================================
 *  SECTION 9 — HOUSEKEEPING (heartbeat LED, future hooks)
 * ==========================================================================*/

static void housekeeping() {
    uint32_t now = millis();
    if (now - g_last_blink_ms >= 500) {
        g_last_blink_ms = now;
#if LED_HEARTBEAT_PIN != 255
        static bool s = false;
        s = !s;
        digitalWrite(LED_HEARTBEAT_PIN, s ? HIGH : LOW);
#endif
    }

    /* Future expansion: read sensors here and push them via:
     *   proto_send("SENS:01:23.5");
     * The ESP32 already ignores unknown frame types gracefully, so adding
     * new asynchronous reports is safe. */
}

/* ============================================================================
 *  SECTION 10 — ARDUINO ENTRYPOINTS
 * ==========================================================================*/

void setup() {
    /* Disable watchdog first thing — protects us from a WDT-induced reset loop
     * if a previous firmware crashed mid-loop. We re-enable below. */
    wdt_disable();

    /* Main protocol UART to ESP32. */
    Serial.begin(BAUD_RATE);

#if DEBUG_ON_SERIAL1
    /* Optional human-readable debug stream on UART1 (PD2/PD3). */
    Serial1.begin(115200);
    Serial1.print(F("[ATmega128] boot v")); Serial1.println(F(FW_VERSION));
#endif

#if LED_HEARTBEAT_PIN != 255
    pinMode(LED_HEARTBEAT_PIN, OUTPUT);
#endif

    relays_init();
    proto_decoder_reset();

    /* Announce reset to the ESP32 so it knows to resync persisted states. */
    send_nack("BOOT");

    /* Enable watchdog: ~2 s window. Any loop pass that takes longer than this
     * resets the chip. wdt_reset() is called every iteration. */
    wdt_enable(WDTO_2S);
}

void loop() {
    uart_pump();
    housekeeping();
    wdt_reset();
}
