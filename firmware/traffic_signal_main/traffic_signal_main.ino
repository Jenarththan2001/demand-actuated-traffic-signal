// ═══════════════════════════════════════════════════════════════
// Microcontroller-Based Demand Actuated Traffic Signal System
// ESP32 DevKit | Arduino IDE
// Embedded systems project
//
// Hardware layout (18 GPIO total):
//   Traffic lights — paired (NS share one signal, EW share one signal):
//     NS pair : R=25  Y=26  G=27
//     EW pair : R=32  Y=33  G=23
//
//   OLED displays — 4 physical OLEDs wired as 2 pairs on 2 I2C buses:
//     bus0 (NS pair): SDA=21  SCL=22  — North OLED + South OLED both at 0x3C
//     bus1 (EW pair): SDA=16  SCL=17  — East  OLED + West  OLED both at 0x3C
//
//   Break beam sensors — 8 pins (entry + exit × 4 lanes):
//     North : Entry=4   Exit=5   (INPUT_PULLUP)
//     South : Entry=13  Exit=14  (INPUT_PULLUP)
//     East  : Entry=18  Exit=19  (INPUT_PULLUP)
//     West  : Entry=15  Exit=12  (INPUT_PULLUP)
//
// FSM: ALL_RED → NS_GREEN → NS_YELLOW → ALL_RED → EW_GREEN → EW_YELLOW → repeat
// Timing: minGreen=5s | +2s per vehicle in queue | maxGreen=20s | yellow=3s | allRed=2s
// ═══════════════════════════════════════════════════════════════

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ─── Traffic Light Pins (paired) ──────────────────────────────
const int NS_R = 25, NS_Y = 26, NS_G = 27;
const int EW_R = 32, EW_Y = 33, EW_G = 23;

// ─── Sensor Pins ──────────────────────────────────────────────
const int N_ENTRY = 4,  N_EXIT = 5;
const int S_ENTRY = 13, S_EXIT = 14;
const int E_ENTRY = 18, E_EXIT = 19;
const int W_ENTRY = 15, W_EXIT = 12;

// ─── OLED — 2 buses, 2 OLEDs per bus (same address 0x3C, same content) ──
TwoWire bus0 = TwoWire(0);
TwoWire bus1 = TwoWire(1);
Adafruit_SSD1306 oledNS(128, 64, &bus0, -1);
Adafruit_SSD1306 oledEW(128, 64, &bus1, -1);

// ─── Vehicle Counts ───────────────────────────────────────────
volatile int northCount = 0, southCount = 0;
volatile int eastCount  = 0, westCount  = 0;

// ─── Debounce Timestamps ──────────────────────────────────────
volatile unsigned long db_NE=0, db_NX=0;
volatile unsigned long db_SE=0, db_SX=0;
volatile unsigned long db_EE=0, db_EX=0;
volatile unsigned long db_WE=0, db_WX=0;
const unsigned long DEBOUNCE_MS = 200;

// ─── FSM ──────────────────────────────────────────────────────
enum Phase { ALL_RED, NS_GREEN, NS_YELLOW, EW_GREEN, EW_YELLOW };
Phase currentPhase = ALL_RED;
unsigned long phaseStart    = 0;
unsigned long phaseDuration = 0;

const unsigned long MIN_GREEN    = 5000;
const unsigned long EXTRA_PER_V  = 2000;
const unsigned long MAX_GREEN    = 20000;
const unsigned long YELLOW_TIME  = 3000;
const unsigned long ALL_RED_TIME = 2000;

int lastServed = 0;   // 0 = NS was last, 1 = EW was last

// ════════════════════════════════════════════════════════════════
// ISRs — Break Beam Sensors (FALLING edge + 200ms debounce)
// Count fires immediately when beam breaks — vehicle is in queue
// from the moment its front arrives, not after it fully passes.
// 200ms debounce window covers any re-trigger within one vehicle pass.
// ════════════════════════════════════════════════════════════════
void IRAM_ATTR isr_NE() { if(millis()-db_NE>DEBOUNCE_MS){ northCount++;                 db_NE=millis(); } }
void IRAM_ATTR isr_NX() { if(millis()-db_NX>DEBOUNCE_MS){ if(northCount>0)northCount--; db_NX=millis(); } }
void IRAM_ATTR isr_SE() { if(millis()-db_SE>DEBOUNCE_MS){ southCount++;                 db_SE=millis(); } }
void IRAM_ATTR isr_SX() { if(millis()-db_SX>DEBOUNCE_MS){ if(southCount>0)southCount--; db_SX=millis(); } }
void IRAM_ATTR isr_EE() { if(millis()-db_EE>DEBOUNCE_MS){ eastCount++;                  db_EE=millis(); } }
void IRAM_ATTR isr_EX() { if(millis()-db_EX>DEBOUNCE_MS){ if(eastCount>0)eastCount--;   db_EX=millis(); } }
void IRAM_ATTR isr_WE() { if(millis()-db_WE>DEBOUNCE_MS){ westCount++;                  db_WE=millis(); } }
void IRAM_ATTR isr_WX() { if(millis()-db_WX>DEBOUNCE_MS){ if(westCount>0)westCount--;   db_WX=millis(); } }

// ════════════════════════════════════════════════════════════════
// Signal Output
// ════════════════════════════════════════════════════════════════
void setAllRed() {
  digitalWrite(NS_R, HIGH); digitalWrite(NS_Y, LOW); digitalWrite(NS_G, LOW);
  digitalWrite(EW_R, HIGH); digitalWrite(EW_Y, LOW); digitalWrite(EW_G, LOW);
}

void applyPhase(Phase p) {
  setAllRed();   // always clear first — software interlock prevents conflicting greens
  switch (p) {
    case NS_GREEN:  digitalWrite(NS_G, HIGH); digitalWrite(NS_R, LOW); break;
    case NS_YELLOW: digitalWrite(NS_Y, HIGH); digitalWrite(NS_R, LOW); break;
    case EW_GREEN:  digitalWrite(EW_G, HIGH); digitalWrite(EW_R, LOW); break;
    case EW_YELLOW: digitalWrite(EW_Y, HIGH); digitalWrite(EW_R, LOW); break;
    default: break;
  }
}

// ════════════════════════════════════════════════════════════════
// Priority + Timing
// ════════════════════════════════════════════════════════════════
int chooseDirection() {
  noInterrupts();
  int ns = northCount + southCount;
  int ew = eastCount  + westCount;
  interrupts();

  int other        = (lastServed == 0) ? 1 : 0;   // direction NOT last served (0=NS, 1=EW)
  int otherCount   = (other == 0) ? ns : ew;
  int currentCount = (lastServed == 0) ? ns : ew;

  // If the other side has ANY vehicles waiting — always switch to it (prevents starvation)
  if (otherCount > 0)   return other;

  // Other side is empty — if current side still has demand, serve it again
  if (currentCount > 0) return lastServed;

  // Both zero — round-robin to the other side
  return other;
}

unsigned long calcGreenTime(int q) {
  unsigned long t = MIN_GREEN + (unsigned long)q * EXTRA_PER_V;
  return (t > MAX_GREEN) ? MAX_GREEN : t;
}

// ════════════════════════════════════════════════════════════════
// OLED Display
// ════════════════════════════════════════════════════════════════

// Layout on 128×64:
//   y= 0 : direction label  (textSize 1, 8px)
//   y=10 : state bar        (textSize 2, 16px) — inverted for RED, framed for YELLOW
//   y=32 : countdown number (textSize 3, 24px, centred)
//   y=56 : queue count      (textSize 1, 8px)

void drawOLED(Adafruit_SSD1306 &oled, const char *label,
              const char *state, int remaining, int queue) {
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);

  // Direction label
  oled.setTextSize(1);
  oled.setCursor(0, 0);
  oled.print(label);

  // State bar — visual distinction
  if (strcmp(state, "RED") == 0) {
    oled.fillRect(0, 10, 128, 20, SSD1306_WHITE);
    oled.setTextColor(SSD1306_BLACK);
    oled.setTextSize(2);
    oled.setCursor(40, 13);
    oled.print(state);           // "RED" centred in white bar
    oled.setTextColor(SSD1306_WHITE);
  } else if (strcmp(state, "YELLOW") == 0) {
    oled.drawRect(0, 10, 128, 20, SSD1306_WHITE);
    oled.setTextSize(2);
    oled.setCursor(16, 13);
    oled.print(state);           // "YELLOW" in framed box
  } else {                       // GREEN
    oled.setTextSize(2);
    oled.setCursor(22, 13);
    oled.print(state);           // "GREEN" plain
  }

  // Countdown — large centred number
  char buf[4];
  sprintf(buf, "%d", remaining);
  int cw = (int)strlen(buf) * 18;   // textSize 3: each char ~18px wide
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(3);
  oled.setCursor((128 - cw) / 2, 32);
  oled.print(buf);

  // Queue count
  oled.setTextSize(1);
  oled.setCursor(0, 56);
  oled.print("Queue: ");
  oled.print(queue);

  oled.display();
}

void updateOLEDs() {
  unsigned long now     = millis();
  unsigned long elapsed = now - phaseStart;
  int remaining = (int)((phaseDuration > elapsed ? phaseDuration - elapsed : 0) / 1000);

  noInterrupts();
  int ns = northCount + southCount;
  int ew = eastCount  + westCount;
  interrupts();

  const char *nsState, *ewState;
  switch (currentPhase) {
    case NS_GREEN:  nsState = "GREEN";  ewState = "RED";    break;
    case NS_YELLOW: nsState = "YELLOW"; ewState = "RED";    break;
    case EW_GREEN:  nsState = "RED";    ewState = "GREEN";  break;
    case EW_YELLOW: nsState = "RED";    ewState = "YELLOW"; break;
    default:        nsState = "RED";    ewState = "RED";    break;
  }

  drawOLED(oledNS, "NORTH / SOUTH", nsState, remaining, ns);
  drawOLED(oledEW, "EAST  / WEST",  ewState, remaining, ew);
}

// ════════════════════════════════════════════════════════════════
// FSM Update — non-blocking (called every loop)
// ════════════════════════════════════════════════════════════════
void updateFSM() {
  unsigned long now = millis();
  if (now - phaseStart < phaseDuration) return;

  switch (currentPhase) {
    case ALL_RED: {
      int dir = chooseDirection();
      lastServed = dir;
      noInterrupts();
      int q = (dir == 0) ? (northCount + southCount) : (eastCount + westCount);
      interrupts();
      currentPhase  = (dir == 0) ? NS_GREEN : EW_GREEN;
      phaseDuration = calcGreenTime(q);
      phaseStart    = now;
      applyPhase(currentPhase);
      Serial.printf("[FSM] %s | queue=%d | green=%lus\n",
                    (dir==0) ? "NS_GREEN" : "EW_GREEN", q, phaseDuration/1000);
      break;
    }
    case NS_GREEN:
      currentPhase = NS_YELLOW; phaseDuration = YELLOW_TIME;  phaseStart = now;
      applyPhase(NS_YELLOW);  Serial.println("[FSM] NS_YELLOW"); break;

    case NS_YELLOW:
      currentPhase = ALL_RED;  phaseDuration = ALL_RED_TIME; phaseStart = now;
      applyPhase(ALL_RED);    Serial.println("[FSM] ALL_RED");   break;

    case EW_GREEN:
      currentPhase = EW_YELLOW; phaseDuration = YELLOW_TIME;  phaseStart = now;
      applyPhase(EW_YELLOW);  Serial.println("[FSM] EW_YELLOW"); break;

    case EW_YELLOW:
      currentPhase = ALL_RED;  phaseDuration = ALL_RED_TIME; phaseStart = now;
      applyPhase(ALL_RED);    Serial.println("[FSM] ALL_RED");   break;
  }
}

// ════════════════════════════════════════════════════════════════
// Setup + Loop
// ════════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  Serial.println("Traffic Signal System — GR-07 | Starting...");

  // Traffic light outputs
  int tlPins[] = {NS_R, NS_Y, NS_G, EW_R, EW_Y, EW_G};
  for (int i = 0; i < 6; i++) pinMode(tlPins[i], OUTPUT);

  // Sensor inputs
  pinMode(N_ENTRY, INPUT_PULLUP);  pinMode(N_EXIT, INPUT_PULLUP);
  pinMode(S_ENTRY, INPUT_PULLUP);  pinMode(S_EXIT, INPUT_PULLUP);
  pinMode(E_ENTRY, INPUT_PULLUP);  pinMode(E_EXIT, INPUT_PULLUP);
  pinMode(W_ENTRY, INPUT_PULLUP);  pinMode(W_EXIT, INPUT_PULLUP);

  // Attach ISRs — FALLING fires the moment beam breaks (vehicle front arrives)
  attachInterrupt(digitalPinToInterrupt(N_ENTRY), isr_NE, FALLING);
  attachInterrupt(digitalPinToInterrupt(N_EXIT),  isr_NX, FALLING);
  attachInterrupt(digitalPinToInterrupt(S_ENTRY), isr_SE, FALLING);
  attachInterrupt(digitalPinToInterrupt(S_EXIT),  isr_SX, FALLING);
  attachInterrupt(digitalPinToInterrupt(E_ENTRY), isr_EE, FALLING);
  attachInterrupt(digitalPinToInterrupt(E_EXIT),  isr_EX, FALLING);
  attachInterrupt(digitalPinToInterrupt(W_ENTRY), isr_WE, FALLING);
  attachInterrupt(digitalPinToInterrupt(W_EXIT),  isr_WX, FALLING);

  // OLED init
  bus0.begin(21, 22);
  bus1.begin(16, 17);

  if (!oledNS.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("[ERR] NS OLED not found — check SDA=21 SCL=22");
  } else {
    oledNS.clearDisplay();
    oledNS.setTextColor(SSD1306_WHITE);
    oledNS.setTextSize(2);  oledNS.setCursor(22, 14); oledNS.print("GR-07");
    oledNS.setTextSize(1);  oledNS.setCursor(4,  44); oledNS.print("N/S Signal  READY");
    oledNS.display();
    Serial.println("[OK] NS OLED ready");
  }

  if (!oledEW.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("[ERR] EW OLED not found — check SDA=16 SCL=17");
  } else {
    oledEW.clearDisplay();
    oledEW.setTextColor(SSD1306_WHITE);
    oledEW.setTextSize(2);  oledEW.setCursor(22, 14); oledEW.print("GR-07");
    oledEW.setTextSize(1);  oledEW.setCursor(4,  44); oledEW.print("E/W Signal  READY");
    oledEW.display();
    Serial.println("[OK] EW OLED ready");
  }

  // Start FSM in ALL_RED
  setAllRed();
  currentPhase  = ALL_RED;
  phaseDuration = ALL_RED_TIME;
  phaseStart    = millis();
  Serial.println("[FSM] ALL_RED — system started.");
}

void loop() {
  updateFSM();

  // Update OLEDs every 500 ms — non-blocking
  static unsigned long lastOLED = 0;
  if (millis() - lastOLED >= 500) {
    lastOLED = millis();
    updateOLEDs();
  }

  // Serial status every 1 s
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    noInterrupts();
    int n=northCount, s=southCount, e=eastCount, w=westCount;
    interrupts();
    Serial.printf("N:%d S:%d E:%d W:%d | NS:%d EW:%d\n", n, s, e, w, n+s, e+w);
  }
}
