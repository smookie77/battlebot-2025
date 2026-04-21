#include <Bluepad32.h>
#define R_SPEED 26
#define L_SPEED 25
#define L_BRK 12
#define L_DIR 14
#define R_BRK 27
#define R_DIR 33
GamepadPtr myGamepad = nullptr;
int leftX = 0;
int leftY = 0;
int brake = 0;
int throttle = 0;
int maxSpeed = 135;

void onConnectedGamepad(GamepadPtr gp) {
  GamepadProperties props = gp->getProperties();
  char macStr[18];
  snprintf(macStr, sizeof(macStr), "%02X:%02X:%02X:%02X:%02X:%02X",
    props.btaddr[0], props.btaddr[1], props.btaddr[2],
    props.btaddr[3], props.btaddr[4], props.btaddr[5]);
  Serial.println(macStr);
  const char* allowedMAC = "90:FB:A6:BD:0D:F4";
  if (strcmp(macStr, allowedMAC) != 0) {
    Serial.println("Unknown controller, rejecting.");
    gp->disconnect();
    return;
  }
  myGamepad = gp;
  Serial.println("Connected!");
}

void onDisconnectedGamepad(GamepadPtr gp) {
  myGamepad = nullptr;
  digitalWrite(L_DIR, LOW);
  digitalWrite(R_DIR, LOW);
  analogWrite(L_BRK, 255);
  analogWrite(R_BRK, 255);
  analogWrite(L_SPEED, 0);
  analogWrite(R_SPEED, 0);
  Serial.println("Disconnected!");
}

void readInputs() {
  brake    = myGamepad->brake();
  throttle = myGamepad->throttle();
  leftX    = myGamepad->axisX();
  leftY    = myGamepad->axisY();
  int dpad = myGamepad->dpad();
  if (dpad & DPAD_UP)    maxSpeed = 195;
  if (dpad & DPAD_RIGHT) maxSpeed = 135;
  if (dpad & DPAD_DOWN)  maxSpeed = 85;
  Serial.print("leftX: "); Serial.print(leftX);
  Serial.print(" | leftY: "); Serial.print(leftY);
  Serial.print(" | throttle: "); Serial.print(throttle);
  Serial.print(" | brake: "); Serial.print(brake);
  Serial.print(" | maxSpeed: "); Serial.println(maxSpeed);
  if (myGamepad->miscButtons() & MISC_BUTTON_SYSTEM) {
    ESP.restart();
  }
}

void drive() {
  if (myGamepad->buttons() & BUTTON_Y) {
    digitalWrite(L_DIR, LOW);
    digitalWrite(R_DIR, LOW);
    analogWrite(L_BRK, 255);
    analogWrite(R_BRK, 255);
    analogWrite(L_SPEED, 0);
    analogWrite(R_SPEED, 0);
    return;
  }

  bool stickCentered = (abs(leftY) < 15) && (abs(leftX) < 30);
  int speed = 0;
  if (throttle > 10 && !stickCentered) {
    speed = map(throttle, 0, 1023, 0, maxSpeed);
    digitalWrite(L_DIR, HIGH);
    digitalWrite(R_DIR, LOW);
    analogWrite(L_BRK, 0);
    analogWrite(R_BRK, 0);
  } else if (brake > 10 && !stickCentered) {
    speed = map(brake, 0, 1023, 0, maxSpeed);
    digitalWrite(L_DIR, LOW);
    digitalWrite(R_DIR, HIGH);
    analogWrite(L_BRK, 0);
    analogWrite(R_BRK, 0);
  } else {
    digitalWrite(L_DIR, LOW);
    digitalWrite(R_DIR, LOW);
    analogWrite(L_SPEED, 0);
    analogWrite(R_SPEED, 0);
    analogWrite(L_BRK, 255);
    analogWrite(R_BRK, 255);
    return;
  }

  float downFactor  = (leftY + 512.0f) / 1024.0f;
  float rightFactor = leftX / 512.0f;
  rightFactor = constrain(rightFactor, -1.0f, 1.0f);

  float lSpeed = speed;
  float rSpeed = speed;

  if (rightFactor > 0) {
    rSpeed = speed * (1.0f - downFactor * rightFactor);
  } else {
    lSpeed = speed * (1.0f - downFactor * (-rightFactor));
  }

  analogWrite(L_SPEED, (int)constrain(lSpeed, 0, maxSpeed));
  analogWrite(R_SPEED, (int)constrain(rSpeed, 0, maxSpeed));
  delay(10);
}

void setup() {
  Serial.begin(115200);
  BP32.setup(&onConnectedGamepad, &onDisconnectedGamepad);
  BP32.enableVirtualDevice(false);
  BP32.forgetBluetoothKeys();
  pinMode(L_BRK, OUTPUT);
  pinMode(R_BRK, OUTPUT);
  pinMode(L_DIR, OUTPUT);
  pinMode(R_DIR, OUTPUT);
  digitalWrite(L_DIR, LOW);
  digitalWrite(R_DIR, LOW);
  analogWrite(L_BRK, 255);  // Brake on
  analogWrite(R_BRK, 255);
  analogWrite(L_SPEED, 0);
  analogWrite(R_SPEED, 0);
  Serial.println("Ready.");
}

void loop() {
  BP32.update();
  if (myGamepad == nullptr || !myGamepad->isConnected()) return;
  readInputs();
  drive();
}