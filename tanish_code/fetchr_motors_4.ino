struct GpioRegs {
  volatile uint32_t OUT;
  volatile uint32_t OMR;
  volatile uint32_t RES0[2];
  volatile uint32_t IOCR[4];
  volatile uint32_t RES1;
  volatile uint32_t IN;
};

#define GPIO1 ((GpioRegs *)PORT1)
#define GPIO2 ((GpioRegs *)PORT2)
#define GPIO5 ((GpioRegs *)PORT5)

#define MODE_OUT 0x80
#define MODE_IN_PULLUP 0x10

struct Pin {
  GpioRegs *port;
  uint8_t bit;
};

struct PS2State {
  bool ok;
  uint8_t mode;
  uint16_t buttons;
  uint8_t lx;
  uint8_t ly;
  uint8_t rx;
  uint8_t ry;
};

struct Motor {
  const char *name;
  Pin step;
  Pin dir;
  uint8_t liftDir;
  int8_t side;
  int8_t front;
  float speed;
  uint32_t periodUs;
  uint32_t lastStepUs;
  long position;
};

const Pin PS2_CLK = {GPIO5, 2};
const Pin PS2_ATT = {GPIO5, 3};
const Pin PS2_CMD = {GPIO5, 4};
const Pin PS2_DAT = {GPIO1, 15};

const Pin EN_PIN = {GPIO1, 10};

const Pin LINK_AUTO = {GPIO5, 6};
const Pin LINK_RELEASE = {GPIO5, 7};
const Pin LINK_CLOSE = {GPIO1, 14};
const Pin LINK_OPEN = {GPIO2, 13};

#define BTN_SELECT 0
#define BTN_L3 1
#define BTN_R3 2
#define BTN_START 3
#define BTN_R2 9
#define BTN_R1 11

Motor motors[4] = {
  {"X", {GPIO1, 0}, {GPIO2, 12}, 0, -1, 1, 0.0f, 0, 0, 0},
  {"Y", {GPIO1, 1}, {GPIO2, 11}, 0, -1, -1, 0.0f, 0, 0, 0},
  {"Z", {GPIO1, 8}, {GPIO1, 9}, 1, 1, -1, 0.0f, 0, 0, 0},
  {"A", {GPIO5, 0}, {GPIO5, 1}, 1, 1, 1, 0.0f, 0, 0, 0}
};

const int DEAD_MOTOR = -1;

const int STICK_CENTER = 128;
const int DEADZONE = 30;
const float MAX_PULSES_PER_SEC = 3200.0f;
const float MIN_PULSES_PER_SEC = 200.0f;
const unsigned long PS2_POLL_MS = 30;
const unsigned long PRINT_MS = 1000;
const int PS2_LOST_LIMIT = 10;

int ps2BadCount = 0;
bool ps2Ok = false;
unsigned long lastPoll = 0;
unsigned long lastPrint = 0;
float cmdUp = 0.0f;
float cmdSide = 0.0f;
float cmdFront = 0.0f;
bool autoMode = false;
uint16_t prevButtons = 0;

void pinMode2(Pin p, uint8_t mode) {
  uint8_t reg = p.bit / 4;
  uint8_t shift = (p.bit % 4) * 8;
  uint32_t r = p.port->IOCR[reg];
  r &= ~(0xFFUL << shift);
  r |= ((uint32_t)mode << shift);
  p.port->IOCR[reg] = r;
}

static inline void pinHigh(Pin p) {
  p.port->OMR = (1UL << p.bit);
}

static inline void pinLow(Pin p) {
  p.port->OMR = (1UL << (p.bit + 16));
}

static inline int pinRead(Pin p) {
  return (p.port->IN >> p.bit) & 1;
}

void ps2PinsInit() {
  pinHigh(PS2_CLK);
  pinHigh(PS2_ATT);
  pinHigh(PS2_CMD);
  pinMode2(PS2_CLK, MODE_OUT);
  pinMode2(PS2_ATT, MODE_OUT);
  pinMode2(PS2_CMD, MODE_OUT);
  pinMode2(PS2_DAT, MODE_IN_PULLUP);
}

uint8_t ps2Byte(uint8_t out) {
  uint8_t in = 0;
  for (int i = 0; i < 8; i++) {
    if (out & (1 << i)) {
      pinHigh(PS2_CMD);
    } else {
      pinLow(PS2_CMD);
    }
    pinLow(PS2_CLK);
    delayMicroseconds(15);
    if (pinRead(PS2_DAT)) {
      in |= (1 << i);
    }
    pinHigh(PS2_CLK);
    delayMicroseconds(15);
  }
  pinHigh(PS2_CMD);
  delayMicroseconds(20);
  return in;
}

void ps2Transfer(const uint8_t *tx, uint8_t *rx, int n) {
  pinLow(PS2_ATT);
  delayMicroseconds(20);
  for (int i = 0; i < n; i++) {
    uint8_t r = ps2Byte(tx[i]);
    if (rx) {
      rx[i] = r;
    }
  }
  pinHigh(PS2_ATT);
  delayMicroseconds(50);
}

void ps2ConfigAnalog() {
  const uint8_t enterCfg[] = {0x01, 0x43, 0x00, 0x01, 0x00};
  const uint8_t setAnalog[] = {0x01, 0x44, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00, 0x00};
  const uint8_t exitCfg[] = {0x01, 0x43, 0x00, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A};
  ps2Transfer(enterCfg, NULL, sizeof(enterCfg));
  delay(5);
  ps2Transfer(setAnalog, NULL, sizeof(setAnalog));
  delay(5);
  ps2Transfer(exitCfg, NULL, sizeof(exitCfg));
  delay(5);
}

PS2State ps2Read() {
  const uint8_t poll[9] = {0x01, 0x42, 0x00, 0, 0, 0, 0, 0, 0};
  uint8_t r[9];
  ps2Transfer(poll, r, 9);
  PS2State s;
  s.mode = r[1];
  s.ok = (r[2] == 0x5A);
  s.buttons = (uint16_t)~((uint16_t)r[3] | ((uint16_t)r[4] << 8));
  s.rx = r[5];
  s.ry = r[6];
  s.lx = r[7];
  s.ly = r[8];
  return s;
}

float stickValue(uint8_t raw, bool invert) {
  int d = (int)raw - STICK_CENTER;
  if (invert) {
    d = -d;
  }
  if (d > -DEADZONE && d < DEADZONE) {
    return 0.0f;
  }
  float v;
  if (d > 0) {
    v = (float)(d - DEADZONE) / (float)(127 - DEADZONE);
  } else {
    v = (float)(d + DEADZONE) / (float)(128 - DEADZONE);
  }
  if (v > 1.0f) {
    v = 1.0f;
  }
  if (v < -1.0f) {
    v = -1.0f;
  }
  return v;
}

void linkInit() {
  pinLow(LINK_AUTO);
  pinLow(LINK_RELEASE);
  pinLow(LINK_CLOSE);
  pinLow(LINK_OPEN);
  pinMode2(LINK_AUTO, MODE_OUT);
  pinMode2(LINK_RELEASE, MODE_OUT);
  pinMode2(LINK_CLOSE, MODE_OUT);
  pinMode2(LINK_OPEN, MODE_OUT);
}

void linkSet(Pin p, bool on) {
  if (on) {
    pinHigh(p);
  } else {
    pinLow(p);
  }
}

void handleClawButtons(uint16_t buttons) {
  uint16_t pressed = buttons & (uint16_t)~prevButtons;
  prevButtons = buttons;
  if (pressed & (1 << BTN_R3)) {
    autoMode = !autoMode;
    if (autoMode) {
      Serial.println(">> Claw mode = AUTO");
    } else {
      Serial.println(">> Claw mode = MANUAL");
    }
  }
  linkSet(LINK_AUTO, autoMode);
  linkSet(LINK_RELEASE, (buttons & (1 << BTN_L3)) != 0);
  linkSet(LINK_CLOSE, (buttons & (1 << BTN_R1)) != 0);
  linkSet(LINK_OPEN, (buttons & (1 << BTN_R2)) != 0);
}

void linkIdle() {
  linkSet(LINK_RELEASE, false);
  linkSet(LINK_CLOSE, false);
  linkSet(LINK_OPEN, false);
}

void motorsInit() {
  pinHigh(EN_PIN);
  pinMode2(EN_PIN, MODE_OUT);
  for (int i = 0; i < 4; i++) {
    pinLow(motors[i].step);
    pinLow(motors[i].dir);
    pinMode2(motors[i].step, MODE_OUT);
    pinMode2(motors[i].dir, MODE_OUT);
  }
}

void motorsEnable() {
  pinLow(EN_PIN);
}

void stopAll() {
  cmdUp = 0.0f;
  cmdSide = 0.0f;
  cmdFront = 0.0f;
  for (int i = 0; i < 4; i++) {
    motors[i].speed = 0.0f;
    motors[i].periodUs = 0;
  }
}

void updateMotorSpeeds() {
  for (int i = 0; i < 4; i++) {
    if (i == DEAD_MOTOR) {
      motors[i].speed = 0.0f;
      motors[i].periodUs = 0;
      continue;
    }
    float v = cmdUp + cmdSide * (float)motors[i].side + cmdFront * (float)motors[i].front;
    if (v > 1.0f) {
      v = 1.0f;
    }
    if (v < -1.0f) {
      v = -1.0f;
    }
    motors[i].speed = v;
    if (v == 0.0f) {
      motors[i].periodUs = 0;
      continue;
    }
    uint8_t level;
    if (v > 0.0f) {
      level = motors[i].liftDir;
    } else {
      level = 1 - motors[i].liftDir;
    }
    if (level) {
      pinHigh(motors[i].dir);
    } else {
      pinLow(motors[i].dir);
    }
    float mag = fabs(v);
    float pps = MIN_PULSES_PER_SEC + (MAX_PULSES_PER_SEC - MIN_PULSES_PER_SEC) * mag;
    motors[i].periodUs = (uint32_t)(1000000.0f / pps);
  }
}

void runSteppers() {
  uint32_t now = micros();
  for (int i = 0; i < 4; i++) {
    if (motors[i].periodUs == 0) {
      continue;
    }
    if ((uint32_t)(now - motors[i].lastStepUs) >= motors[i].periodUs) {
      motors[i].lastStepUs = now;
      pinHigh(motors[i].step);
      delayMicroseconds(3);
      pinLow(motors[i].step);
      if (motors[i].speed > 0.0f) {
        motors[i].position++;
      } else {
        motors[i].position--;
      }
    }
  }
}

void handlePS2() {
  PS2State s = ps2Read();
  if (s.ok && s.mode == 0x41) {
    ps2ConfigAnalog();
    s.ok = false;
  }
  if (s.ok) {
    ps2BadCount = 0;
    ps2Ok = true;
    cmdSide = stickValue(s.lx, false);
    cmdFront = stickValue(s.ly, true);
    cmdUp = stickValue(s.ry, true);
    updateMotorSpeeds();
    handleClawButtons(s.buttons);
  } else {
    ps2BadCount++;
    if (ps2BadCount >= PS2_LOST_LIMIT) {
      ps2Ok = false;
      stopAll();
      linkIdle();
      ps2ConfigAnalog();
      ps2BadCount = 0;
    }
  }
}

void printStatus() {
  if (!ps2Ok) {
    Serial.print("PS2:lost (motors holding) | ");
  }
  if (autoMode) {
    Serial.print("CLAW:AUTO | ");
  } else {
    Serial.print("CLAW:MANUAL | ");
  }
  Serial.print("up=");
  Serial.print(cmdUp, 2);
  Serial.print(" side=");
  Serial.print(cmdSide, 2);
  Serial.print(" front=");
  Serial.print(cmdFront, 2);
  for (int i = 0; i < 4; i++) {
    Serial.print(" | ");
    Serial.print(motors[i].name);
    if (i == DEAD_MOTOR) {
      Serial.print(" OFF");
      continue;
    }
    Serial.print(" v=");
    Serial.print(motors[i].speed, 2);
    Serial.print(" pos=");
    Serial.print(motors[i].position);
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(500);
  motorsInit();
  linkInit();
  ps2PinsInit();
  delay(300);
  ps2ConfigAnalog();
  motorsEnable();
  Serial.println("Fetchr motors: PS2 drives X Y Z A");
  Serial.print("  EN pin P1.10 = ");
  Serial.println(pinRead(EN_PIN));
  if (DEAD_MOTOR >= 0 && DEAD_MOTOR < 4) {
    Serial.print("  Motor ");
    Serial.print(motors[DEAD_MOTOR].name);
    Serial.println(" is turned OFF in code");
  }
  Serial.println("  Left stick  = move platform (left/right, forward/back)");
  Serial.println("  Right stick up/down = raise/lower platform");
  Serial.println("  Let go of sticks = motors stop and hold");
  Serial.println("  R1 hold = close claw, R2 hold = open claw (MANUAL)");
  Serial.println("  R3 = claw MANUAL <-> AUTO, L3 = release in AUTO");
}

void loop() {
  if (millis() - lastPoll >= PS2_POLL_MS) {
    lastPoll = millis();
    handlePS2();
  }
  runSteppers();
  if (millis() - lastPrint >= PRINT_MS) {
    lastPrint = millis();
    printStatus();
  }
}
