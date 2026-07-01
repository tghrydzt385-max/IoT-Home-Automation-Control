# Smart Home Controller — Arduino IDE Edition

ESP32 (gateway) + ATmega128 (relay driver) — كل الكود `.ino` يفتح في Arduino IDE
مباشرة.

```
Home Assistant ↔ MQTT ↔ ESP32 ↔ UART ↔ ATmega128 ↔ Opto+Tx ↔ Relays (32 ch)
```

---

## محتويات المشروع

```
ATmega128_Relay_Controller/
  └── ATmega128_Relay_Controller.ino   ← فولدر السكتش (Arduino IDE شرط الاسم
                                          نفسه للفولدر وللملف)

ESP32_Gateway/
  └── ESP32_Gateway.ino                ← فولدر سكتش ESP32
```

---

## A) ATmega128 Setup

### 1. تثبيت MegaCore

في Arduino IDE:

1. **File → Preferences → Additional Boards Manager URLs** → ضيف:
   ```
   https://mcudude.github.io/MegaCore/package_MCUdude_MegaCore_index.json
   ```
2. **Tools → Board → Boards Manager** → ابحث عن **MegaCore** → Install
3. اختار من Tools:
   - **Board:** MegaCore → ATmega128
   - **Clock:** External 16 MHz (لو عندك كريستال 16 ميجا — الأكثر شيوعاً)
   - **BOD:** 2.7V
   - **Pinout:** AVR pinout
   - **Bootloader:** No bootloader (لو هتستخدم ISP programmer)

### 2. التوصيل والـ Programming

أنت محتاج **ISP programmer** (USBasp أو USBtinyISP أو Arduino as ISP):

| ATmega128 pin | ISP programmer |
|---------------|----------------|
| MOSI (PB2)    | MOSI           |
| MISO (PB3)    | MISO           |
| SCK (PB1)     | SCK            |
| RESET (PEN)   | RESET          |
| VCC, GND      | VCC, GND       |

في Arduino IDE: **Tools → Programmer → USBasp** (أو اللي معاك)
ثم **Sketch → Upload Using Programmer** (Ctrl+Shift+U)

### 3. خريطة الـ Relays

كل الـ 32 relay متوزعة على pins متاحة في ATmega128. الجدول الكامل موجود في
الـ `.ino`. الـ pins تجنّبت:
- **PE0/PE1** — UART0 (للتواصل مع ESP32)
- **PB1/PB2/PB3** — ISP programming

لو حابب تغيّر توزيع pin معيّن، عدّل في array `RELAY_PINS[]` في أول السكتش — مفيش
حاجة تانية تتغير.

### 4. Polarity

في أول الكود:
```c
#define RELAY_ACTIVE_LOW    1
```
- **`1`** = relay board بيشتغل بـ LOW (الشائع في الـ boards الجاهزة بـ optocouplers)
- **`0`** = active-high transistor stage

---

## B) ESP32 Setup

### 1. تثبيت ESP32 core

1. **File → Preferences → Additional Boards Manager URLs** → ضيف:
   ```
   https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
   ```
2. **Tools → Board → Boards Manager** → ابحث عن **esp32** → Install
3. **Tools → Board** → ESP32 Arduino → **ESP32 Dev Module**

### 2. تثبيت المكتبات

**Sketch → Include Library → Manage Libraries** → ثبّت:
- **PubSubClient** by Nick O'Leary

(`Preferences` و `WiFi` جاية مع ESP32 core، مش محتاج تثبت.)

### 3. تعديل الإعدادات

افتح `ESP32_Gateway.ino` وعدل في القسم **SECTION 1 — USER CONFIGURATION**:

```c
#define WIFI_SSID         "اسم الواي فاي"
#define WIFI_PASSWORD     "الباسورد"
#define MQTT_BROKER       "192.168.1.10"   // IP بتاع Home Assistant
#define MQTT_USER         "homeassistant"
#define MQTT_PASS         "كلمة سر MQTT"
```

### 4. Upload

اربط ESP32 بـ USB → اختار الـ COM port → Upload (Ctrl+U).

---

## C) التوصيل بين ESP32 و ATmega128

| ESP32 GPIO | اتجاه | ATmega128 pin           |
|-----------:|:-----:|--------------------------|
| GPIO17 (TX2) | →    | PE0 / RXD0 (chip pin 2)  |
| GPIO16 (RX2) | ←    | PE1 / TXD0 (chip pin 3)  |
| GND        | —    | GND                      |

### ⚠ Voltage Levels — مهم جداً

- ATmega128 بيشتغل عادةً على **5 V**
- ESP32 GPIOs على **3.3 V** و **مش 5V-tolerant**

**لازم تستخدم Level Shifter ثنائي الاتجاه** على الخطين الاتنين:
- **TXS0108E** breakout (الأسهل، auto-direction)
- أو **BSS138 + 10kΩ pull-ups** (الكلاسيك)

لو وصلت الـ 5V TX من ATmega مباشرة على ESP32 RX، بعد فترة قصيرة هيتلف الـ pin
أو الـ chip كله.

### Baud Rate

الافتراضي **115200 8N1** — مناسب لمسافات قصيرة (أقل من 30 سم) ووصلات نظيفة.
لو الوصلة طويلة أو فيها تشويش، انزل لـ **57600** — غيّر في:
- `ATmega128_Relay_Controller.ino`: `#define BAUD_RATE`
- `ESP32_Gateway.ino`: `#define UART_LINK_BAUD`

كمان حط **مكثف 100nF** قريب من Vcc الـ ATmega128 وقريب من Vcc الـ ESP32.

---

## D) UART Protocol

ASCII مع framing و XOR checksum. أمثلة بايتات حقيقية (`<STX>=0x02`, `<ETX>=0x03`,
`<LF>=0x0A`):

| الاتجاه | البايتات | المعنى |
|---------|----------|--------|
| ESP→AVR | `<STX>SET:01:1:48<ETX><LF>`   | شغّل relay 1 |
| ESP→AVR | `<STX>SET:01:0:49<ETX><LF>`   | اطفي relay 1 |
| ESP→AVR | `<STX>ALL:0:6E<ETX><LF>`      | اطفي الكل |
| ESP→AVR | `<STX>GET:05:65<ETX><LF>`     | اقرأ حالة relay 5 |
| ESP→AVR | `<STX>PING:5C<ETX><LF>`       | heartbeat |
| AVR→ESP | `<STX>ACK:01:1:48<ETX><LF>`   | تأكيد relay 1 ON |
| AVR→ESP | `<STX>STATE:01:1:5A<ETX><LF>` | push للحالة |
| AVR→ESP | `<STX>NACK:BOOT:14<ETX><LF>`  | الـ AVR عمل reset |
| AVR→ESP | `<STX>NACK:UNK:1F<ETX><LF>`   | أمر مش معروف |
| AVR→ESP | `<STX>PONG:5D<ETX><LF>`       | رد heartbeat |

**سمات حماية:**
- XOR checksum بيرفض الفريمات المعطوبة
- ESP32 بيعيد إرسال SET لحد 3 مرات لو ما جاش ACK خلال 250ms
- الـ decoder بيـ resync لو حصل stray byte
- ATmega128 بيبعت `NACK:BOOT` لما يعمل reset → ESP32 بيـ replay كل الحالات
- Hardware watchdog ~2 ثانية على ATmega128

---

## E) MQTT Topics (Home Assistant)

بفرض `DEVICE_ID = "smarthome_ctrl_01"`:

| Topic                                                       | الاتجاه  | Payload |
|-------------------------------------------------------------|----------|---------|
| `smarthome/smarthome_ctrl_01/relay/1/set`                   | HA→ESP   | `ON` / `OFF` |
| `smarthome/smarthome_ctrl_01/relay/1/state`                 | ESP→HA   | `ON` / `OFF` (retained) |
| `smarthome/smarthome_ctrl_01/availability`                  | ESP→HA   | `online` / `offline` (LWT) |
| `homeassistant/switch/smarthome_ctrl_01/relay_1/config`     | ESP→HA   | HA discovery JSON |

**HA Auto-Discovery** بيتنشر تلقائياً لما ESP32 يتصل بـ MQTT — كل الـ 32 switch
هتظهر في HA UI من غير ما تكتب أي YAML.

### اختبار يدوي

```bash
# تشغيل relay
mosquitto_pub -h 192.168.1.10 -u user -P pw \
  -t smarthome/smarthome_ctrl_01/relay/1/set -m ON

# متابعة كل الرسائل
mosquitto_sub -h 192.168.1.10 -u user -P pw \
  -t 'smarthome/smarthome_ctrl_01/#' -v
```

---

## F) Memory Usage على ATmega128

اللي طلع لما تجمّعت بـ avr-gcc:

```
Program: 4522 bytes (3.5% of 128KB Flash)
Data:     217 bytes (5.3% of 4KB RAM)
```

في مساحة كبيرة جداً لإضافات: sensors، display، Modbus، إلخ.

---

## G) Scalability — إضافة sensors

الـ protocol عنده space لـ command types جديدة من غير ما تكسر اللي موجود.
مثلاً عشان sensor حرارة على ATmega128:

```c
// ضيف في ATmega128 .ino
char body[24];
snprintf(body, sizeof(body), "SENS:01:%.1f", temperature);
proto_send(body);
```

و في ESP32 ضيف case جديد في `handle_frame()` يـ publish على
`smarthome/<id>/sensor/1/state`. الـ protocol parser في الاتنين بيتجاهل الفريمات
اللي مش بيعرفها، فالإضافة آمنة وما بتأثرش على relays.
