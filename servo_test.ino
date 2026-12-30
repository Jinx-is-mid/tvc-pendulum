// for finding the spot where the servo horn sits perfectly straight
// DO NOT power the servo off the nano 5V pin, use the UBEC

#include <Servo.h>

const int SERVO_PIN = 9;
// shrink these before hooking it to the gimbal or something is gonna snap
const int LOWEST = 1000;
const int HIGHEST = 2000;

Servo servo;
int spot = 1500;  // supposed to be the middle, probably isnt

void moveTo(int us) {
  spot = constrain(us, LOWEST, HIGHEST);
  servo.writeMicroseconds(spot);
  Serial.println(spot);
}

// same thing but slow, so it doesnt try to launch itself off the table
void glideTo(int us) {
  while (spot != us) {
    spot += constrain(us - spot, -5, 5);
    servo.writeMicroseconds(spot);
    delay(20);
  }
  Serial.println(spot);
}

void sweep() {
  int start = spot;  // so it goes back where it was after
  glideTo(LOWEST);
  glideTo(HIGHEST);
  glideTo(start);
}

void setup() {
  Serial.begin(115200);
  servo.writeMicroseconds(spot);
  servo.attach(SERVO_PIN);
  Serial.println("type 1000-2000 to move, + or - to nudge, s to sweep");
}

void loop() {
  if (!Serial.available()) return;

  String typed = Serial.readStringUntil('\n');
  typed.trim();

  // anything else you type just gets ignored
  if (typed == "s") sweep();
  else if (typed == "+") moveTo(spot + 5);
  else if (typed == "-") moveTo(spot - 5);
  else if (typed.toInt() > 0) moveTo(typed.toInt());
}
