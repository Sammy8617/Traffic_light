 int lights[4][3] = {
  {7, 6, 5},   // UP
  {10, 9, 8},  // DOWN
  {4, 3, 2},   // RIGHT
  {13, 12, 11} // LEFT
};

void setup() {
  Serial.begin(9600);
  for (int i = 2; i <= 13; i++) {
    pinMode(i, OUTPUT);
    digitalWrite(i, LOW);
  }
}

void loop() {
  if (Serial.available()) {
    char signal = Serial.read();
    int phase = signal - '0';  // Convert char to int
    activatePhase(phase);
    Serial.println(phase); // Optional: send confirmation back
  }
}

void activatePhase(int lane) {
  // Turn off all
  for (int i = 0; i < 4; i++) {
    digitalWrite(lights[i][0], HIGH); // red ON
    digitalWrite(lights[i][1], LOW);  // yellow OFF
    digitalWrite(lights[i][2], LOW);  // green OFF
  }

  // Enable green for current lane
  digitalWrite(lights[lane][0], LOW);   // red OFF
  digitalWrite(lights[lane][1], LOW);   // yellow OFF
  digitalWrite(lights[lane][2], HIGH);  // green ON
}

