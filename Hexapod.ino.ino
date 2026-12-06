/*
  ESP32 HEXAPOD - BLUETOOTH CONTROL
  Body: Thingiverse 3130196
  Servos: 18 x MG90S
  Controller: ESP32
  Drivers: 2 x PCA9685

  PCA1 = 0x40 -> Legs 1, 2, 3
  PCA2 = 0x41 -> Legs 4, 5, 6

  I2C:
  SDA = GPIO21
  SCL = GPIO22

  Bluetooth name: ESP32_HEXAPOD

  COMMANDS:
  0 = HOME / STOP
  1 = FORWARD
  2 = BACKWARD
  3 = RIGHT
  4 = LEFT
  5 = ROTATE LEFT
  6 = ROTATE RIGHT

  S15 to S100 = SPEED
*/

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "BluetoothSerial.h"

// ---------------- BLUETOOTH ----------------

BluetoothSerial SerialBT;

const char* BT_NAME = "ESP32_HEXAPOD";

// ---------------- PCA9685 ----------------

Adafruit_PWMServoDriver PCA1(0x40);
Adafruit_PWMServoDriver PCA2(0x41);

const uint8_t SERVO_FREQ = 50;

const uint16_t SERVO_MIN_US = 500;
const uint16_t SERVO_MAX_US = 2400;

// ---------------- SERVO CLASS ----------------

class ServoPCA {
public:

  Adafruit_PWMServoDriver* pca;
  uint8_t channel;

  ServoPCA() : pca(nullptr), channel(0) {}

  void attach(Adafruit_PWMServoDriver* driver, uint8_t ch) {
    pca = driver;
    channel = ch;
  }

  void write(int angle) {

    if (!pca) return;

    angle = constrain(angle, 0, 180);

    uint32_t us = map(
      angle, 0, 180,
      SERVO_MIN_US, SERVO_MAX_US
    );

    uint16_t ticks =
      (uint16_t)((us * 4096UL * SERVO_FREQ) / 1000000UL);

    pca->setPWM(channel, 0, ticks);
  }
};

ServoPCA s[18];

// ---------------- CALIBRATION ----------------

// Joint order: Coxa, Femur, Tibia

int home[6][3] = {
  {75, 90, 100},
  {70, 90, 115},
  {70, 90, 100},
  {105, 90, 110},
  {75, 90, 90},
  {110, 100, 115}
};

int trim[6][3] = {
  {0,0,0},
  {0,0,0},
  {0,0,0},
  {0,0,0},
  {0,0,0},
  {0,0,0}
};

int dir[6][3] = {
  {+1,+1,+1},
  {+1,+1,+1},
  {+1,+1,+1},
  {+1,+1,+1},
  {+1,+1,+1},
  {+1,+1,+1}
};

const int SERVO_SAFE_MIN = 10;
const int SERVO_SAFE_MAX = 170;

// ---------------- TRIPOD GAIT ----------------

const uint8_t groupA[3] = {0, 2, 4};
const uint8_t groupB[3] = {1, 3, 5};

const int coxaForwardSign[6] = {
  -1, -1, -1, +1, +1, +1
};

// ---------------- MOVEMENT SETTINGS ----------------

int STEP = 22;
int LIFT = 15;
int TURN = 20;

int GAIT_DELAY = 60;

int mode = 0;
int phase = 0;

float cur[6][3];

// ---------------- HELPER FUNCTIONS ----------------

int commandAngle(
  uint8_t leg,
  uint8_t joint,
  float logicalAngle
) {

  float a = home[leg][joint]
    + trim[leg][joint]
    + dir[leg][joint]
    * (logicalAngle - home[leg][joint]);

  return constrain(
    (int)round(a),
    SERVO_SAFE_MIN,
    SERVO_SAFE_MAX
  );
}

void writeJoint(
  uint8_t leg,
  uint8_t joint,
  float logicalAngle
) {

  int idx = leg * 3 + joint;

  s[idx].write(
    commandAngle(leg, joint, logicalAngle)
  );

  cur[leg][joint] = logicalAngle;
}

void setLeg(
  uint8_t leg,
  float coxa,
  float femur,
  float tibia
) {

  writeJoint(leg, 0, coxa);
  writeJoint(leg, 1, femur);
  writeJoint(leg, 2, tibia);
}

void setHomeImmediate() {

  for (int l = 0; l < 6; l++) {

    setLeg(
      l,
      home[l][0],
      home[l][1],
      home[l][2]
    );
  }
}

void resetGait() {
  phase = 0;
}

void smoothLeg(
  uint8_t leg,
  float c,
  float f,
  float t,
  int steps = 4
) {

  float sc = cur[leg][0];
  float sf = cur[leg][1];
  float st = cur[leg][2];

  for (int i = 1; i <= steps; i++) {

    float q = (float)i / steps;

    setLeg(
      leg,
      sc + (c - sc) * q,
      sf + (f - sf) * q,
      st + (t - st) * q
    );

    delay(2);
  }
}

void liftLeg(uint8_t l) {

  smoothLeg(
    l,
    cur[l][0],
    home[l][1] - LIFT,
    home[l][2] + LIFT,
    3
  );
}

void lowerLeg(uint8_t l, float coxaTarget) {

  smoothLeg(
    l,
    coxaTarget,
    home[l][1],
    home[l][2],
    3
  );
}

void swingLegForward(uint8_t l) {

  float c = home[l][0]
    + coxaForwardSign[l] * STEP;

  smoothLeg(
    l, c,
    home[l][1] - LIFT,
    home[l][2] + LIFT,
    4
  );
}

void swingLegBack(uint8_t l) {

  float c = home[l][0]
    - coxaForwardSign[l] * STEP;

  smoothLeg(
    l, c,
    home[l][1] - LIFT,
    home[l][2] + LIFT,
    4
  );
}

void stanceLegForward(uint8_t l) {

  float c = home[l][0]
    + coxaForwardSign[l] * STEP;

  smoothLeg(
    l, c,
    home[l][1],
    home[l][2],
    4
  );
}

void stanceLegBack(uint8_t l) {

  float c = home[l][0]
    - coxaForwardSign[l] * STEP;

  smoothLeg(
    l, c,
    home[l][1],
    home[l][2],
    4
  );
}

// ---------------- FORWARD ----------------

void moveForward() {

  if (phase == 0) {

    for (int i = 0; i < 3; i++)
      liftLeg(groupA[i]);

    for (int i = 0; i < 3; i++)
      stanceLegBack(groupB[i]);
  }

  if (phase == 1) {

    for (int i = 0; i < 3; i++)
      swingLegForward(groupA[i]);

    for (int i = 0; i < 3; i++)
      stanceLegBack(groupB[i]);
  }

  if (phase == 2) {

    for (int i = 0; i < 3; i++) {

      lowerLeg(
        groupA[i],
        home[groupA[i]][0]
        + coxaForwardSign[groupA[i]] * STEP
      );
    }

    for (int i = 0; i < 3; i++)
      liftLeg(groupB[i]);
  }

  if (phase == 3) {

    for (int i = 0; i < 3; i++)
      stanceLegBack(groupA[i]);

    for (int i = 0; i < 3; i++)
      swingLegForward(groupB[i]);

    for (int i = 0; i < 3; i++) {

      lowerLeg(
        groupB[i],
        home[groupB[i]][0]
        + coxaForwardSign[groupB[i]] * STEP
      );
    }
  }

  phase = (phase + 1) % 4;
}

// ---------------- BACKWARD ----------------

void moveBackward() {

  if (phase == 0) {

    for (int i = 0; i < 3; i++)
      liftLeg(groupA[i]);

    for (int i = 0; i < 3; i++)
      stanceLegForward(groupB[i]);
  }

  if (phase == 1) {

    for (int i = 0; i < 3; i++)
      swingLegBack(groupA[i]);

    for (int i = 0; i < 3; i++)
      stanceLegForward(groupB[i]);
  }

  if (phase == 2) {

    for (int i = 0; i < 3; i++) {

      lowerLeg(
        groupA[i],
        home[groupA[i]][0]
        - coxaForwardSign[groupA[i]] * STEP
      );
    }

    for (int i = 0; i < 3; i++)
      liftLeg(groupB[i]);
  }

  if (phase == 3) {

    for (int i = 0; i < 3; i++)
      stanceLegForward(groupA[i]);

    for (int i = 0; i < 3; i++)
      swingLegBack(groupB[i]);

    for (int i = 0; i < 3; i++) {

      lowerLeg(
        groupB[i],
        home[groupB[i]][0]
        - coxaForwardSign[groupB[i]] * STEP
      );
    }
  }

  phase = (phase + 1) % 4;
}

// ---------------- SIDEWAYS ----------------

void moveSideways(int sign) {

  for (int i = 0; i < 3; i++)
    liftLeg(groupA[i]);

  for (int i = 0; i < 3; i++) {

    uint8_t l = groupA[i];

    smoothLeg(
      l,
      home[l][0] + sign * TURN,
      home[l][1] - LIFT,
      home[l][2] + LIFT,
      4
    );
  }

  for (int i = 0; i < 3; i++) {

    lowerLeg(
      groupA[i],
      home[groupA[i]][0] + sign * TURN
    );
  }

  for (int i = 0; i < 3; i++)
    liftLeg(groupB[i]);

  for (int i = 0; i < 3; i++) {

    uint8_t l = groupB[i];

    smoothLeg(
      l,
      home[l][0] - sign * TURN,
      home[l][1] - LIFT,
      home[l][2] + LIFT,
      4
    );
  }

  for (int i = 0; i < 3; i++) {

    lowerLeg(
      groupB[i],
      home[groupB[i]][0] - sign * TURN
    );
  }
}

// ---------------- ROTATION ----------------

void rotateRobot(int sign) {

  for (int i = 0; i < 3; i++)
    liftLeg(groupA[i]);

  for (int i = 0; i < 3; i++)
    liftLeg(groupB[i]);

  for (int i = 0; i < 3; i++) {

    uint8_t a = groupA[i];
    uint8_t b = groupB[i];

    smoothLeg(
      a,
      home[a][0] + sign * TURN,
      home[a][1] - LIFT,
      home[a][2] + LIFT,
      4
    );

    smoothLeg(
      b,
      home[b][0] - sign * TURN,
      home[b][1] - LIFT,
      home[b][2] + LIFT,
      4
    );
  }

  for (int i = 0; i < 3; i++) {

    uint8_t a = groupA[i];
    uint8_t b = groupB[i];

    lowerLeg(a, home[a][0] + sign * TURN);
    lowerLeg(b, home[b][0] - sign * TURN);
  }
}

// ---------------- BLUETOOTH COMMAND ----------------

void handleBluetooth() {

  static String input = "";

  while (SerialBT.available()) {

    char ch = SerialBT.read();

    if (ch == '\n' || ch == '\r') {

      input.trim();

      if (input.length() > 0) {

        if (input[0] == 'S' || input[0] == 's') {

          int speedValue = input.substring(1).toInt();

          speedValue = constrain(speedValue, 15, 100);

          GAIT_DELAY = map(speedValue, 15, 100, 80, 20);

          SerialBT.println("Speed updated");
        }

        else {

          int r = input.toInt();

          if (r == 0) {

            mode = 0;
            resetGait();
            setHomeImmediate();

            SerialBT.println("STOP / HOME");
          }

          else if (r >= 1 && r <= 6) {

            mode = r;
            resetGait();

            const char* names[] = {
              "Home",
              "Forward",
              "Backward",
              "Right",
              "Left",
              "Rotate Left",
              "Rotate Right"
            };

            SerialBT.println(names[r]);
          }

          else {

            SerialBT.println("Invalid command");
          }
        }
      }

      input = "";
    }

    else if (input.length() < 15) {

      input += ch;
    }
  }
}

// ---------------- SETUP ----------------

void setup() {

  Serial.begin(115200);

  // I2C
  Wire.begin(21, 22);

  // PCA9685
  PCA1.begin();
  PCA2.begin();

  PCA1.setOscillatorFrequency(27000000);
  PCA2.setOscillatorFrequency(27000000);

  PCA1.setPWMFreq(SERVO_FREQ);
  PCA2.setPWMFreq(SERVO_FREQ);

  delay(20);

  // PCA1: Legs 1, 2, 3
  for (int j = 0; j < 9; j++) {
    s[j].attach(&PCA1, j);
  }

  // PCA2: Legs 4, 5, 6
  for (int j = 0; j < 9; j++) {
    s[9 + j].attach(&PCA2, j);
  }

  // Bluetooth
  if (!SerialBT.begin(BT_NAME)) {

    Serial.println("Bluetooth failed");

  } else {

    Serial.println("Bluetooth started");
  }

  delay(500);

  // Home position
  setHomeImmediate();

  Serial.println("ESP32 HEXAPOD READY");
  Serial.println("Bluetooth: ESP32_HEXAPOD");
  Serial.println("Commands: 0 to 6");
  Serial.println("Speed: S15 to S100");
}

// ---------------- MAIN LOOP ----------------

void loop() {

  handleBluetooth();

  switch (mode) {

    case 1:
      moveForward();
      break;

    case 2:
      moveBackward();
      break;

    case 3:
      moveSideways(+1);
      break;

    case 4:
      moveSideways(-1);
      break;

    case 5:
      rotateRobot(-1);
      break;

    case 6:
      rotateRobot(+1);
      break;

    default:
      delay(2);
      return;
  }

  delay(GAIT_DELAY);
}