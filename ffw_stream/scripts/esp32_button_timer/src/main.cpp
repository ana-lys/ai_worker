// BOOT button (GPIO0) timer for mic latency measurement.
//
// Both clicks of the tactile switch are stamped in an ISR with
// esp_timer_get_time() (us since boot, ~1 us, no debounce delay): the FIRST
// contact closure (press) and the FIRST contact opening (release) are the
// moments that matter. Contact bounce right after either edge is ignored
// (LOCKOUT_US).
//
// Serial protocol (USB-Serial-JTAG, line based):
//   host -> "P<seq>\n"            ping
//   dev  -> "T <seq> <esp_us>\n"  reply, stamped as soon as the ping is read
//   dev  -> "B <esp_us>\n"        button press  (contact closes)
//   dev  -> "R <esp_us>\n"        button release (contact opens)
// The host maps esp_us to its own clock from min-RTT pings (NTP style).
#include <Arduino.h>
#include "esp_timer.h"

static const int BTN = 0;
static const int64_t LOCKOUT_US = 30000;
struct Ev { int64_t t; char kind; };
static volatile Ev q[64];
static volatile uint32_t q_head = 0, q_tail = 0;
static volatile int64_t last_edge = -LOCKOUT_US;
static volatile bool down = false;

static void IRAM_ATTR on_edge() {
  const int64_t t = esp_timer_get_time();
  if (t - last_edge < LOCKOUT_US) return;  // bounce
  const bool low = digitalRead(BTN) == LOW;
  if (low == down) return;                  // no state change
  down = low;
  last_edge = t;
  q[q_head % 64].t = t;
  q[q_head % 64].kind = low ? 'B' : 'R';
  q_head = q_head + 1;
}

void setup() {
  Serial.begin(115200);
  pinMode(BTN, INPUT_PULLUP);
  down = digitalRead(BTN) == LOW;
  attachInterrupt(digitalPinToInterrupt(BTN), on_edge, CHANGE);
}

static char line[32];
static size_t len = 0;

void loop() {
  while (Serial.available()) {
    const int c = Serial.read();
    const int64_t now = esp_timer_get_time();
    if (c == '\n') {
      line[len] = 0;
      if (len > 1 && line[0] == 'P') {
        Serial.printf("T %s %lld\n", line + 1, (long long)now);
      }
      len = 0;
    } else if (len < sizeof(line) - 1) {
      line[len++] = static_cast<char>(c);
    }
  }
  while (q_tail != q_head) {
    Serial.printf("%c %lld\n", q[q_tail % 64].kind, (long long)q[q_tail % 64].t);
    q_tail = q_tail + 1;
  }
}
