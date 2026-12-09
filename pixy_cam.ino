#define I2C_PORT PORT5
#define SCL_BIT  6
#define SDA_BIT  7
#define HALF_US  10

const float CAM_HEIGHT_CM = 99.06f;
const float SQUARE_IN = 20.0f;
const float CAL_OBJ_HEIGHT_CM = 10.5f;
const float OBJ_HEIGHT_CM = 10.5f;

const bool CAL_SAVED = false;
const float CAL_PX[4] = {0.0f, 0.0f, 0.0f, 0.0f};
const float CAL_PY[4] = {0.0f, 0.0f, 0.0f, 0.0f};

const float IMG_CX = 128.0f;
const float IMG_CY = 100.0f;

const uint8_t MIN_W = 2;
const uint8_t MIN_H = 2;
const unsigned long PRINT_MS = 100;
const int CAL_SAMPLES = 15;

const char *CORNER_NAMES[4] = {
  "corner 1 = X motor corner (0,0)",
  "corner 2 = A motor corner (20,0)",
  "corner 3 = Z motor corner (20,20)",
  "corner 4 = Y motor corner (0,20)"
};

struct Blob {
  bool seen;
  uint8_t x;
  uint8_t y;
  uint8_t w;
  uint8_t h;
};

uint8_t pixyAddr = 0x01;
float calPx[4];
float calPy[4];
bool calValid = false;
double homog[9];
float nadirX = 10.0f;
float nadirY = 10.0f;
unsigned long lastPrint = 0;
int pixyFailCount = 0;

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
  if (!pixyQuery(sig, r)) {
    return false;
  }
  if (r[0] == 0) {
    return true;
  }
  if (r[3] < MIN_W || r[4] < MIN_H) {
    return true;
  }
  b.seen = true;
  b.x = r[1];
  b.y = r[2];
  b.w = r[3];
  b.h = r[4];
  return true;
}

bool solve8(double a[8][9], double out[8]) {
  for (int col = 0; col < 8; col++) {
    int best = col;
    for (int row = col + 1; row < 8; row++) {
      if (fabs(a[row][col]) > fabs(a[best][col])) {
        best = row;
      }
    }
    if (fabs(a[best][col]) < 1e-12) {
      return false;
    }
    if (best != col) {
      for (int k = 0; k < 9; k++) {
        double t = a[col][k];
        a[col][k] = a[best][k];
        a[best][k] = t;
      }
    }
    for (int row = 0; row < 8; row++) {
      if (row == col) {
        continue;
      }
      double f = a[row][col] / a[col][col];
      for (int k = col; k < 9; k++) {
        a[row][k] -= f * a[col][k];
      }
    }
  }
  for (int i = 0; i < 8; i++) {
    out[i] = a[i][8] / a[i][i];
  }
  return true;
}

void mapRaw(float u, float v, float &outX, float &outY) {
  double d = homog[6] * u + homog[7] * v + 1.0;
  outX = (float)((homog[0] * u + homog[1] * v + homog[2]) / d);
  outY = (float)((homog[3] * u + homog[4] * v + homog[5]) / d);
}

bool buildHomography() {
  const float fx[4] = {0.0f, SQUARE_IN, SQUARE_IN, 0.0f};
  const float fy[4] = {0.0f, 0.0f, SQUARE_IN, SQUARE_IN};
  double a[8][9];
  for (int i = 0; i < 4; i++) {
    double u = calPx[i];
    double v = calPy[i];
    double X = fx[i];
    double Y = fy[i];
    double r1[9] = {u, v, 1.0, 0.0, 0.0, 0.0, -u * X, -v * X, X};
    double r2[9] = {0.0, 0.0, 0.0, u, v, 1.0, -u * Y, -v * Y, Y};
    for (int k = 0; k < 9; k++) {
      a[2 * i][k] = r1[k];
      a[2 * i + 1][k] = r2[k];
    }
  }
  double h[8];
  if (!solve8(a, h)) {
    return false;
  }
  for (int i = 0; i < 8; i++) {
    homog[i] = h[i];
  }
  homog[8] = 1.0;
  mapRaw(IMG_CX, IMG_CY, nadirX, nadirY);
  return true;
}

void pixelToFloor(float u, float v, float &xIn, float &yIn) {
  float mx;
  float my;
  mapRaw(u, v, mx, my);
  float k = (CAM_HEIGHT_CM - OBJ_HEIGHT_CM) / (CAM_HEIGHT_CM - CAL_OBJ_HEIGHT_CM);
  xIn = nadirX + (mx - nadirX) * k;
  yIn = nadirY + (my - nadirY) * k;
}

void printBlob(const char *name, bool ok, Blob &b) {
  Serial.print(name);
  if (!ok) {
    Serial.print(" pixy error");
    return;
  }
  if (!b.seen) {
    Serial.print(" none                                   ");
    return;
  }
  Serial.print(" px=(");
  Serial.print(b.x);
  Serial.print(",");
  Serial.print(b.y);
  Serial.print(") ");
  if (calValid) {
    float xIn;
    float yIn;
    pixelToFloor((float)b.x, (float)b.y, xIn, yIn);
    Serial.print("x=");
    Serial.print(xIn, 1);
    Serial.print("in y=");
    Serial.print(yIn, 1);
    Serial.print("in (");
    Serial.print(xIn * 2.54f, 1);
    Serial.print("cm, ");
    Serial.print(yIn * 2.54f, 1);
    Serial.print("cm)");
  } else {
    Serial.print("(not calibrated)");
  }
}

void waitForKey() {
  while (Serial.available() > 0) {
    Serial.read();
  }
  while (true) {
    if (Serial.available() > 0) {
      int c = Serial.read();
      if (c != '\r' && c != '\n') {
        break;
      }
    }
  }
  delay(50);
  while (Serial.available() > 0) {
    Serial.read();
  }
}

bool averagePoint(float &ax, float &ay) {
  float sx = 0.0f;
  float sy = 0.0f;
  int n = 0;
  unsigned long t0 = millis();
  while (n < CAL_SAMPLES && millis() - t0 < 5000) {
    Blob b;
    bool found = false;
    if (pixyGetBlob(1, b)) {
      if (b.seen) {
        found = true;
      }
    }
    if (!found) {
      if (pixyGetBlob(2, b)) {
        if (b.seen) {
          found = true;
        }
      }
    }
    if (found) {
      sx += b.x;
      sy += b.y;
      n++;
    }
    delay(40);
  }
  if (n < CAL_SAMPLES / 2) {
    return false;
  }
  ax = sx / n;
  ay = sy / n;
  return true;
}

void runCalibration() {
  Serial.println();
  Serial.println("=== CALIBRATION ===");
  Serial.println("Put the container (pink or green) exactly on each corner of the 20in square.");
  Serial.println("Type n and press Enter when it is in place. Type n to retry if a corner fails.");
  for (int i = 0; i < 4; i++) {
    bool done = false;
    while (!done) {
      Serial.print("Place it on ");
      Serial.println(CORNER_NAMES[i]);
      waitForKey();
      float ax;
      float ay;
      if (averagePoint(ax, ay)) {
        calPx[i] = ax;
        calPy[i] = ay;
        Serial.print("  got px=(");
        Serial.print(ax, 1);
        Serial.print(",");
        Serial.print(ay, 1);
        Serial.println(")");
        done = true;
      } else {
        Serial.println("  Pixy did not see it. Check it is boxed in PixyMon, then try again.");
      }
    }
  }
  if (buildHomography()) {
    calValid = true;
    Serial.println("Calibration done. Paste these 3 lines into the code to keep it after reset:");
    Serial.println("const bool CAL_SAVED = true;");
    Serial.print("const float CAL_PX[4] = {");
    for (int i = 0; i < 4; i++) {
      Serial.print(calPx[i], 1);
      Serial.print("f");
      if (i < 3) {
        Serial.print(", ");
      }
    }
    Serial.println("};");
    Serial.print("const float CAL_PY[4] = {");
    for (int i = 0; i < 4; i++) {
      Serial.print(calPy[i], 1);
      Serial.print("f");
      if (i < 3) {
        Serial.print(", ");
      }
    }
    Serial.println("};");
  } else {
    calValid = false;
    Serial.println("Calibration failed (corners too close or in a line). Type c to redo.");
  }
  Serial.println();
}

void sendBlob(bool ok, Blob &b) {
  if (ok && b.seen && calValid) {
    float xIn;
    float yIn;
    pixelToFloor((float)b.x, (float)b.y, xIn, yIn);
    Serial1.print("1,");
    Serial1.print((int)(xIn * 10.0f));
    Serial1.print(",");
    Serial1.print((int)(yIn * 10.0f));
  } else {
    Serial1.print("0,0,0");
  }
}

void sendCoords(bool okPink, Blob &pink, bool okGreen, Blob &green) {
  Serial1.print("$");
  sendBlob(okPink, pink);
  Serial1.print(",");
  sendBlob(okGreen, green);
  Serial1.print("\n");
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(38400);
  delay(500);
  i2cInit();
  delay(300);
  Serial.println("Fetchr Pixy XY: sig 1 = PINK, sig 2 = GREEN");
  if (CAL_SAVED) {
    for (int i = 0; i < 4; i++) {
      calPx[i] = CAL_PX[i];
      calPy[i] = CAL_PY[i];
    }
    if (buildHomography()) {
      calValid = true;
      Serial.println("Using saved calibration.");
    } else {
      Serial.println("Saved calibration is bad. Type c to calibrate.");
    }
  } else {
    Serial.println("Not calibrated yet. Type c and press Enter to calibrate.");
  }
}

void loop() {
  if (Serial.available() > 0) {
    int c = Serial.read();
    if (c == 'c' || c == 'C') {
      runCalibration();
    }
  }
  if (millis() - lastPrint >= PRINT_MS) {
    lastPrint = millis();
    Blob pink;
    Blob green;
    bool okPink = pixyGetBlob(1, pink);
    bool okGreen = pixyGetBlob(2, green);
    if (!okPink && !okGreen) {
      pixyFailCount++;
      if (pixyFailCount % 10 == 1) {
        Serial.println("Pixy not answering. Check SCL->P5.6, SDA->P5.7, GND, and that the Pixy is powered.");
      }
      return;
    }
    pixyFailCount = 0;
    sendCoords(okPink, pink, okGreen, green);
    printBlob("PINK", okPink, pink);
    Serial.print("  |  ");
    printBlob("GREEN", okGreen, green);
    Serial.println();
  }
}
