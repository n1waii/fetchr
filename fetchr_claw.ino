#define LINK_PORT PORT5
#define LINK_AUTO_BIT    0
#define LINK_RELEASE_BIT 1
#define LINK_CLOSE_BIT   2
#define LINK_OPEN_BIT    3

#define I2C_PORT PORT5
#define SCL_BIT  6
#define SDA_BIT  7
#define HALF_US  10

#define SIG_PORT PORT1
#define SIG_BIT  14
#define LX_BAUD  115200

#define NUM_SIGS 1

#define MODE_MANUAL      0
#define MODE_AUTO_SEARCH 1
#define MODE_AUTO_GRABBED 2

struct Blob {
  bool seen;
  uint8_t x;
  uint8_t y;
  uint8_t w;
  uint8_t h;
  float size;
  float tableX;
  float tableY;
  bool rejected;
  float rawSize;
};

const char *SIG_NAMES[NUM_SIGS + 1] = {"", "S1"};

const uint16_t CLAW_OPEN_POS = 20;
const uint16_t CLAW_CLOSED_POS = 720;

const float MAX_SPEED = 3.0f;
const unsigned long LOOP_MS = 40;
const unsigned long PRINT_MS = 250;

const uint8_t MIN_W = 8;
const uint8_t MIN_H = 8;
const uint8_t MAX_W = 240;
const uint8_t MAX_H = 190;
const float MAX_SIZE = 180.0f;

const int CENTER_X = 128;
const int CENTER_TOL = 120;
const float GRAB_SIZE = 150.0f;
const int GRAB_FRAMES = 4;
const int GRAB_MAX_SCORE = 8;
const unsigned long REGRAB_COOLDOWN_MS = 2000;

const float PIX_AX = 40.0f;
const float PIX_AY = 40.0f;
const float PIX_BX = 210.0f;
const float PIX_BY = 160.0f;
const float CM_AX = 10.0f;
const float CM_AY = 10.0f;
const float CM_BX = 40.0f;
const float CM_BY = 30.0f;

void linkInit() {
  uint32_t r = LINK_PORT->IOCR0;
  r &= ~0xFFFFFFFFUL;
  r |= (0x08UL << 24);
  r |= (0x08UL << 16);
  r |= (0x08UL << 8);
  r |= (0x08UL << 0);
  LINK_PORT->IOCR0 = r;
}

static inline bool linkRead(int bit) {
  return ((LINK_PORT->IN >> bit) & 1) != 0;
}

static void i2cLineMode(int bit, uint8_t mode) {
  int shift = (bit - 4) * 8;
  uint32_t r = I2C_PORT->IOCR4;
  r &= ~(0xFFUL << shift);
  r |= ((uint32_t)mode << shift);
  I2C_PORT->IOCR4 = r;
}

static void i2cLineLow(int bit) {
  I2C_PORT->OMR = (1UL << (bit + 16));
  i2cLineMode(bit, 0x80);
}

static void i2cLineRelease(int bit) {
  i2cLineMode(bit, 0x10);
}

static int i2cLineRead(int bit) {
  return (I2C_PORT->IN >> bit) & 1;
}

static void sclHigh() {
  i2cLineRelease(SCL_BIT);
  uint32_t t0 = micros();
  while (!i2cLineRead(SCL_BIT) && (micros() - t0) < 2000) {
  }
}

static void sclLow() {
  i2cLineLow(SCL_BIT);
}

static void sdaHigh() {
  i2cLineRelease(SDA_BIT);
}

static void sdaLow() {
  i2cLineLow(SDA_BIT);
}

void i2cInit() {
  sdaHigh();
  sclHigh();
}

void i2cStart() {
  sdaHigh();
  sclHigh();
  delayMicroseconds(HALF_US);
  sdaLow();
  delayMicroseconds(HALF_US);
  sclLow();
  delayMicroseconds(HALF_US);
}

void i2cStop() {
  sdaLow();
  delayMicroseconds(HALF_US);
  sclHigh();
  delayMicroseconds(HALF_US);
  sdaHigh();
  delayMicroseconds(HALF_US);
}

bool i2cWrite(uint8_t b) {
  for (int i = 7; i >= 0; i--) {
    if (b & (1 << i)) {
      sdaHigh();
    } else {
      sdaLow();
    }
    delayMicroseconds(HALF_US);
    sclHigh();
    delayMicroseconds(HALF_US);
    sclLow();
  }
  sdaHigh();
  delayMicroseconds(HALF_US);
  sclHigh();
  delayMicroseconds(HALF_US);
  bool ack = (i2cLineRead(SDA_BIT) == 0);
  sclLow();
  delayMicroseconds(HALF_US);
  return ack;
}

uint8_t i2cRead(bool ack) {
  uint8_t b = 0;
  sdaHigh();
  for (int i = 7; i >= 0; i--) {
    delayMicroseconds(HALF_US);
    sclHigh();
    delayMicroseconds(HALF_US);
    if (i2cLineRead(SDA_BIT)) {
      b |= (1 << i);
    }
    sclLow();
  }
  if (ack) {
    sdaLow();
  } else {
    sdaHigh();
  }
  delayMicroseconds(HALF_US);
  sclHigh();
  delayMicroseconds(HALF_US);
  sclLow();
  sdaHigh();
  delayMicroseconds(HALF_US);
  return b;
}

bool i2cProbe(uint8_t addr7) {
  i2cStart();
  bool ok = i2cWrite(addr7 << 1);
  i2cStop();
  return ok;
}

uint8_t pixyAddr = 0x01;

bool pixyQuery(uint8_t sig, uint8_t out[5]) {
  i2cStart();
  if (!i2cWrite(pixyAddr << 1)) {
    i2cStop();
    return false;
  }
  if (!i2cWrite(0x50 + sig)) {
    i2cStop();
    return false;
  }
  i2cStart();
  if (!i2cWrite((pixyAddr << 1) | 1)) {
    i2cStop();
    return false;
  }
  for (int i = 0; i < 5; i++) {
    out[i] = i2cRead(i < 4);
  }
  i2cStop();
  return true;
}

bool pixyGetBlob(uint8_t sig, Blob &b) {
  uint8_t r[5];
  b.seen = false;
  b.rejected = false;
  b.rawSize = 0.0f;
  if (!pixyQuery(sig, r)) {
    return false;
  }
  if (r[0] == 0) {
    return true;
  }
  b.rejected = true;
  b.rawSize = sqrt((float)r[3] * (float)r[4]);
  if (r[3] < MIN_W || r[4] < MIN_H) {
    return true;
  }
  if (r[3] > MAX_W || r[4] > MAX_H) {
    return true;
  }
  if (sqrt((float)r[3] * (float)r[4]) > MAX_SIZE) {
    return true;
  }
  b.rejected = false;
  b.seen = true;
  b.x = r[1];
  b.y = r[2];
  b.w = r[3];
  b.h = r[4];
  b.size = sqrt((float)b.w * (float)b.h);
  b.tableX = CM_AX + ((float)b.x - PIX_AX) * (CM_BX - CM_AX) / (PIX_BX - PIX_AX);
  b.tableY = CM_AY + ((float)b.y - PIX_AY) * (CM_BY - CM_AY) / (PIX_BY - PIX_AY);
  return true;
}

static inline void clawHigh() {
  SIG_PORT->OMR = (1UL << SIG_BIT);
}

static inline void clawLow() {
  SIG_PORT->OMR = (1UL << (SIG_BIT + 16));
}

void clawInit() {
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  uint32_t r = SIG_PORT->IOCR12;
  r &= ~(0xF8UL << 16);
  r |= (0x80UL << 16);
  SIG_PORT->IOCR12 = r;
  clawHigh();
}

void clawSendByte(uint8_t b) {
  uint32_t bit = SystemCoreClock / LX_BAUD;
  noInterrupts();
  uint32_t t = DWT->CYCCNT;
  clawLow();
  t += bit;
  while ((int32_t)(DWT->CYCCNT - t) < 0) {
  }
  for (int i = 0; i < 8; i++) {
    if (b & 1) {
      clawHigh();
    } else {
      clawLow();
    }
    b >>= 1;
    t += bit;
    while ((int32_t)(DWT->CYCCNT - t) < 0) {
    }
  }
  clawHigh();
  t += bit;
  while ((int32_t)(DWT->CYCCNT - t) < 0) {
  }
  interrupts();
}

void clawMoveRaw(uint16_t pos, uint16_t timeMs) {
  if (pos > 1000) {
    pos = 1000;
  }
  uint8_t p[10] = {0x55, 0x55, 0xFE, 7, 1,
                   (uint8_t)(pos & 0xFF), (uint8_t)(pos >> 8),
                   (uint8_t)(timeMs & 0xFF), (uint8_t)(timeMs >> 8), 0};
  uint8_t sum = 0;
  for (int i = 2; i < 9; i++) {
    sum += p[i];
  }
  p[9] = (uint8_t)~sum;
  for (int i = 0; i < 10; i++) {
    clawSendByte(p[i]);
  }
}

float clawPercent = 0.0f;
float clawLastSent = -1.0f;

void clawSet(float percent, uint16_t timeMs) {
  if (percent < 0.0f) {
    percent = 0.0f;
  }
  if (percent > 100.0f) {
    percent = 100.0f;
  }
  clawPercent = percent;
  uint16_t pos = CLAW_OPEN_POS + (uint16_t)((float)(CLAW_CLOSED_POS - CLAW_OPEN_POS) * percent / 100.0f);
  clawMoveRaw(pos, timeMs);
  clawLastSent = percent;
}

int robotMode = MODE_MANUAL;
bool prevAuto = false;
bool prevRelease = false;
bool prevOpen = false;
int grabCount = 0;
unsigned long lastGrabRelease = 0;
unsigned long lastPrint = 0;
bool pixyOk = false;
Blob blobs[NUM_SIGS + 1];

const char *modeName(int m) {
  if (m == MODE_MANUAL) {
    return "MANUAL";
  }
  if (m == MODE_AUTO_SEARCH) {
    return "AUTO-SEARCH";
  }
  return "AUTO-GRABBED";
}

void handleLink() {
  bool autoOn = linkRead(LINK_AUTO_BIT);
  bool releaseOn = linkRead(LINK_RELEASE_BIT) || linkRead(LINK_OPEN_BIT);
  bool openOn = linkRead(LINK_OPEN_BIT);
  bool releasePressed = (releaseOn && !prevRelease) || (openOn && !prevOpen);

  if (autoOn && !prevAuto) {
    robotMode = MODE_AUTO_SEARCH;
    grabCount = 0;
    clawSet(0.0f, 500);
    Serial.println(">> Mode = AUTO (claw opened, waiting for target)");
  }
  if (!autoOn && prevAuto) {
    robotMode = MODE_MANUAL;
    Serial.println(">> Mode = MANUAL (R1 close, R2 open)");
  }
  if (releasePressed) {
    if (robotMode == MODE_AUTO_GRABBED) {
      clawSet(0.0f, 500);
      robotMode = MODE_AUTO_SEARCH;
      grabCount = 0;
      lastGrabRelease = millis();
      Serial.println(">> Released object, searching again");
    }
  }
  prevAuto = autoOn;
  prevRelease = releaseOn;
  prevOpen = openOn;
}

void manualControl() {
  bool closeOn = linkRead(LINK_CLOSE_BIT);
  bool openOn = linkRead(LINK_OPEN_BIT);
  if (closeOn == openOn) {
    return;
  }
  float next = clawPercent;
  if (closeOn) {
    next += MAX_SPEED;
  } else {
    next -= MAX_SPEED;
  }
  if (next < 0.0f) {
    next = 0.0f;
  }
  if (next > 100.0f) {
    next = 100.0f;
  }
  if (fabs(next - clawLastSent) >= 1.0f) {
    clawSet(next, 120);
  } else {
    clawPercent = next;
  }
}

void autoControl() {
  if (robotMode != MODE_AUTO_SEARCH) {
    return;
  }
  if (millis() - lastGrabRelease < REGRAB_COOLDOWN_MS) {
    grabCount = 0;
    return;
  }
  bool ready = false;
  for (int sig = 1; sig <= NUM_SIGS; sig++) {
    if (blobs[sig].seen || blobs[sig].rejected) {
      if (blobs[sig].rawSize >= GRAB_SIZE) {
        ready = true;
      }
    }
  }
  if (ready) {
    grabCount += 2;
  } else {
    grabCount -= 1;
  }
  if (grabCount < 0) {
    grabCount = 0;
  }
  if (grabCount > GRAB_MAX_SCORE) {
    grabCount = GRAB_MAX_SCORE;
  }
  if (grabCount >= GRAB_FRAMES * 2) {
    clawSet(100.0f, 500);
    robotMode = MODE_AUTO_GRABBED;
    grabCount = 0;
    Serial.println(">> GRABBED");
  }
}

void printStatus() {
  Serial.print(modeName(robotMode));
  Serial.print(" | claw=");
  Serial.print((int)clawPercent);
  Serial.print("%");
  Serial.print(" | grab=");
  Serial.print(grabCount);
  Serial.print("/");
  Serial.print(GRAB_FRAMES * 2);
  if (!pixyOk) {
    Serial.print(" | PIXY:no reply");
  }
  bool any = false;
  for (uint8_t sig = 1; sig <= NUM_SIGS; sig++) {
    if (!blobs[sig].seen && !blobs[sig].rejected) {
      continue;
    }
    any = true;
    Serial.print(" | ");
    Serial.print(SIG_NAMES[sig]);
    Serial.print(": ");
    if (blobs[sig].rejected) {
      Serial.print("ignored size=");
      Serial.print(blobs[sig].rawSize, 0);
    } else if (blobs[sig].seen) {
      Serial.print("x=");
      Serial.print(blobs[sig].x);
      Serial.print(" y=");
      Serial.print(blobs[sig].y);
      Serial.print(" (");
      Serial.print(blobs[sig].tableX, 1);
      Serial.print("cm, ");
      Serial.print(blobs[sig].tableY, 1);
      Serial.print("cm) size=");
      Serial.print(blobs[sig].size, 0);
    }
  }
  if (!any) {
    Serial.print(" | nothing seen");
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(500);

  clawInit();
  linkInit();
  i2cInit();

  Serial.println("Fetchr claw XMC: claw + Pixy2, commands from motor XMC");
  Serial.println("Scanning for Pixy...");
  bool found = false;
  for (uint8_t a = 1; a < 128; a++) {
    if (i2cProbe(a)) {
      Serial.print("  Device found at 0x");
      Serial.println(a, HEX);
      if (!found) {
        pixyAddr = a;
        found = true;
      }
    }
  }
  if (!found) {
    Serial.println("  Pixy NOT found - check P5.6 / P5.7 / GND and Pixy USB power");
  }

  delay(300);

  for (uint8_t sig = 0; sig <= NUM_SIGS; sig++) {
    blobs[sig].seen = false;
    blobs[sig].rejected = false;
    blobs[sig].rawSize = 0.0f;
  }

  clawSet(0.0f, 500);

  Serial.println("Controls:");
  Serial.println("  R1 hold = close claw, R2 hold = open claw (MANUAL)");
  Serial.println("  R3 = switch MANUAL <-> AUTO");
  Serial.println("  R2 or L3 = release object in AUTO");
}

void loop() {
  unsigned long loopStart = millis();

  pixyOk = true;
  for (uint8_t sig = 1; sig <= NUM_SIGS; sig++) {
    if (!pixyGetBlob(sig, blobs[sig])) {
      pixyOk = false;
    }
  }

  handleLink();
  if (robotMode == MODE_MANUAL) {
    manualControl();
  }

  autoControl();

  if (millis() - lastPrint >= PRINT_MS) {
    lastPrint = millis();
    printStatus();
  }

  static unsigned long lastResend = 0;
  if (millis() - lastResend >= 300) {
    lastResend = millis();
    if (robotMode == MODE_AUTO_GRABBED) {
      clawSet(100.0f, 300);
    } else if (robotMode == MODE_AUTO_SEARCH) {
      clawSet(0.0f, 300);
    }
  }

  unsigned long elapsed = millis() - loopStart;
  if (elapsed < LOOP_MS) {
    delay(LOOP_MS - elapsed);
  }
}