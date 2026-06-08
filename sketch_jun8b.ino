  // Set default servo positions
  servo1.write(angle1);
  servo2.write(angle2);
  servo3.write(angle3);
  servo4.write(angle4);
  Serial.begin(9600);}
void loop() {
  // === Read joystick values ===
  int x1 = analogRead(joy1X);
  int y1 = analogRead(joy1Y);
  int x2 = analogRead(joy2X);
  int y2 = analogRead(joy2Y);
  // === Apply deadzone ===
  if (abs(x1 - centerX1) < DEADZONE) x1 = centerX1;
  if (abs(y1 - centerY1) < DEADZONE) y1 = centerY1;
  if (abs(x2 - centerX2) < DEADZONE) x2 = centerX2;
  if (abs(y2 - centerY2) < DEADZONE) y2 = centerY2;
  // === Joystick 1: Base (absolute → smooth incremental) ===
if (x1 != centerX1) {
  // Target position from joystick
  int targetBase = map(x1, 0, 1023, 0, 180);
  targetBase = constrain(targetBase, 0, 180);
  // Move slowly toward target
  if (angle1 < targetBase) {
    angle1 += 1;   // step size (increase for faster response)
  } else if (angle1 > targetBase) {
    angle1 -= 1;}
  servo1.write(angle1);
  delay(15); // controls speed (higher = slower)
} else {
  // Keep current position if joystick is centered
  servo1.write(angle1);}
  // Shoulder increments slowly
  if (y1 != centerY1) {
    angle2 += (y1 - centerY1) / 100;
    angle2 = constrain(angle2, 0, 180);
    servo2.write(angle2);}
  // === Joystick 2: Elbow (incremental) ===
  if (x2 != centerX2) {
    angle3 += (x2 - centerX2) / 100;
    angle3 = constrain(angle3, 0, 180);
    servo3.write(angle3); }
// === Gripper: Incremental control with limits + speed control ===
if (y2 > centerY2 + DEADZONE) {
  // Target = fully open (safe limit)
  int targetGrip = 130;   // adjust max opening (MG90S safe range)
  if (angle4 < targetGrip) {
    angle4 += 1;  // step size (higher = faster)
 delay(20);
    angle4 = constrain(angle4, 50, 130);
    servo4.write(angle4);  }
  delay(15); // controls speed (higher = slower)} 
else if (y2 < centerY2 - DEADZONE) {
  // Target = fully closed (safe limit)
  int targetGrip = 50;    // adjust min closing (MG90S safe range)
  if (angle4 > targetGrip) {
    angle4 -= 1;  // step size
    delay(20);
    angle4 = constrain(angle4, 50, 130);
    servo4.write(angle4);}
  delay(15); // controls speed} 
else {
  // Stay in current position if joystick is near center
  servo4.write(angle4);}
  delay(20); // smooth response}
