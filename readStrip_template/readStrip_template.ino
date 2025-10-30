#include <Wire.h>

float V1;
float concentration;

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  Serial.println("Initializing...");

  pinMode(A2, INPUT);
}

void loop() {
  
  // Read V1 and convert to voltage (3 pts)
  V1 = analogRead(A2) * (3.3/1024);
  Serial.println(V1);
  delay(10);

  // Linear relationship
  // y = 0.0056x + 1.6276 from Excel
  concentration = (V1 - 1.6276) / 0.0056;
}
