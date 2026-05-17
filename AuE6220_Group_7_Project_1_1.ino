#define TRIG 4
#define ECHO 5
#define LED_PIN 8

// Calibration constants for Sensor 2
const float CAL_A = 0.174439;
const float CAL_B = -5.003998;

// Kalman filter variables
float x_est = 0;         // Estimated distance (mm)
float P = 1000;          // Initial variance
const float Q = 1.2;     // Process noise
const float R = 10.0;    // Measurement noise

float last_est = 0;

// Convergence thresholds
const float varianceThreshold = 5.0;  // microsecond
const float stabilityThreshold = 5; // mm

unsigned long startTime;

void setup() {
  Serial.begin(9600);

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
  pinMode(LED_PIN, OUTPUT);

  digitalWrite(TRIG, LOW);

  startTime = millis();

  Serial.println("=== PROJECT 1.1: Single Sensor Kalman Filtering ===");
  Serial.println("Sensor: S1 (Pins 4/5)\n");
}

float readUltrasonic() {
  // Generate trigger pulse
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);

  // Read echo time (microseconds)
  long duration = pulseIn(ECHO, HIGH, 30000); // 30ms timeout

  return duration;
}

void loop() {
  long pulse = readUltrasonic();

  if (pulse == 0) {
    Serial.println("No echo detected.");
    delay(50);
    return;
  }
  // Prediction
  float x_pred = x_est;
  float P_pred = P + Q;

  // Update
  float K = P_pred / (P_pred + R);
  x_est = x_pred + K * (pulse - x_pred);
  P = (1 - K) * P_pred;
  // Convert using calibration
  float distance_mm = x_est * CAL_A + CAL_B;

  // -------- Kalman Filter --------
  
//  // Prediction
//  float x_pred = x_est;
//  float P_pred = P + Q;
//
//  // Update
//  float K = P_pred / (P_pred + R);
//  x_est = x_pred + K * (distance_mm - x_pred);
//  P = (1 - K) * P_pred;f

  // Print distance + variance
  Serial.print("Pulse: ");
  Serial.print(pulse);
  Serial.print(" | Distance (mm): ");
  Serial.print(distance_mm, 2);
  Serial.print(" | Variance: ");
  Serial.println(P, 2);

  // Convergence check
  if (P < varianceThreshold && abs(x_est - last_est) < stabilityThreshold) {
    unsigned long totalTime = millis() - startTime;

    // Flash LED
    for (int i = 0; i < 3; i++) {
      digitalWrite(LED_PIN, HIGH);
      delay(200);
      digitalWrite(LED_PIN, LOW);
      delay(200);
    }

    Serial.println("\n=== FILTERING CONVERGED ===");
    Serial.print("Final Distance: ");
    Serial.print(distance_mm, 2);
    Serial.println(" mm");
    Serial.print("Final Variance: ");
    Serial.print(P, 4);
    Serial.println(" mm²");
    Serial.print("Processing Time: ");
    Serial.print(totalTime);
    Serial.println(" ms");
    Serial.println("=========================");

    while (true); // Stop program
  }

  last_est = x_est;

  delay(50); // 20 Hz sampling rate
}
