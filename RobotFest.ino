#include <Bluepad32.h>
#define R_SPEED 26
#define L_SPEED 25
#define L_BRK 12
#define L_DIR 14
#define R_BRK 27
#define R_DIR 33
#define MAX_SPEED 128
GamepadPtr myGamepad = nullptr;
int leftX = 0;
int leftY = 0;
int brake = 0;
int throttle = 0;
void onConnectedGamepad(GamepadPtr gp) {
  GamepadProperties props = gp->getProperties();
  char macStr[18];
  snprintf(macStr, sizeof(macStr), "%02X:%02X:%02X:%02X:%02X:%02X",
    props.btaddr[0], props.btaddr[1], props.btaddr[2],
    props.btaddr[3], props.btaddr[4], props.btaddr[5]);
  Serial.println(macStr);

  // 90:FB:A6:BD:0D:F4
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
  Serial.println("Disconnected!");
}
void readInputs() {
  brake    = myGamepad->brake();
  throttle = myGamepad->throttle();
  leftX    = myGamepad->axisX();
  leftY    = myGamepad->axisY();

  Serial.print("leftX: "); Serial.print(leftX);
  Serial.print(" | leftY: "); Serial.print(leftY);
  Serial.print(" | throttle: "); Serial.print(throttle);
  Serial.print(" | brake: "); Serial.println(brake);

  if (myGamepad->miscButtons() & MISC_BUTTON_SYSTEM) {
    ESP.restart();
  }
}
void drive() {
  if (leftY >= 10) {
    digitalWrite(R_DIR, HIGH);
    digitalWrite(L_DIR, LOW);
  } else if (leftY <= -10) {
    digitalWrite(R_DIR, LOW);
    digitalWrite(L_DIR, HIGH);
  }
  int mappedThrottle = map(throttle, 0, 1023, 0, MAX_SPEED);
  int speed = (mappedThrottle > 10) ? mappedThrottle : 0;
  int lSpeed = 0, rSpeed = 0;
  if (leftX >= 0) {
    lSpeed = speed;
    rSpeed = speed * abs(leftY) / 512;
    if (rSpeed > 255) rSpeed = 255;
  } else {
    rSpeed = speed;
    lSpeed = speed * abs(leftY) / 512;
    if (lSpeed > 255) lSpeed = 255;
  }
  int mappedBrake = map(brake, 0, 1023, 0, 255);
  if (mappedBrake > 10) {
    analogWrite(L_BRK, mappedBrake);
    analogWrite(R_BRK, mappedBrake);
  } else {
    analogWrite(L_BRK, 0);
    analogWrite(R_BRK, 0);
  }
  analogWrite(L_SPEED, lSpeed);
  analogWrite(R_SPEED, rSpeed);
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

  // ledcSetup(0, 20000, 8);      
  // ledcAttachPin(R_SPEED, 0);

  // ledcSetup(1, 20000, 8);
  // ledcAttachPin(L_SPEED, 1);
  Serial.println("Ready.");
}
void loop() {
  BP32.update();
  if (myGamepad == nullptr || !myGamepad->isConnected()) {
    return;
  }
  readInputs();
  drive();
}