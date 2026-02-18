
#include <Arduino.h>


// ================= PIN DEFINITIONS =================
const int SENSORS[8] = {A0, A1, A2, A3, A4, A5, 4, 2}; 

#define R_PWM 3     
#define R_IN1 6   
#define R_IN2 7  
#define L_PWM 5      
#define L_IN3 8    
#define L_IN4 9   


float get_position() {
  long sumWeights = 0;
  int count = 0;
  // Weights assigned 10 to 80
  int weights[8] = {10, 20, 30, 40, 50, 60, 70, 80};

  for (int i = 0; i < 8; i++) {
    if (digitalRead(SENSORS[i]) == HIGH) { // Change to LOW if needed
      sumWeights += weights[i];
      count++;
    }
  }

  if (count == 0) return -1.0;     // Return -1 to indicate "Line Lost"
  return (float)sumWeights / count; // Example: (60+70)/2 = 65
}

// ================= MOTOR DRIVE =================
void motor_drive(int left, int right) {
  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);

  // Left Motor
  digitalWrite(L_IN3, left >= 0 ? LOW : HIGH);
  digitalWrite(L_IN4, left >= 0 ? HIGH : LOW);
  analogWrite(L_PWM, abs(left));

  // Right Motor
  digitalWrite(R_IN1, right >= 0 ? LOW : HIGH);
  digitalWrite(R_IN2, right >= 0 ? HIGH : LOW);
  analogWrite(R_PWM, abs(right));
}

// ================= PID & SPEED CONSTANTS =================
float Kp = 10.50;    // Start small with this weighting system
float Ki = 0.0; 
float Kd = 17.250;   

int baseSpeed = 130;
const float SETPOINT = 45.0; // The "Sweet Spot" (Center of 10 and 80)

// ================= GLOBALS =================
float lastError = 0;
float integral = 0;
float lastValidPosition = SETPOINT; // To remember the line position

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  for(int i=0; i<8; i++) pinMode(SENSORS[i], INPUT);
  
  pinMode(R_PWM, OUTPUT); pinMode(R_IN1, OUTPUT); pinMode(R_IN2, OUTPUT);
  pinMode(L_PWM, OUTPUT); pinMode(L_IN3, OUTPUT); pinMode(L_IN4, OUTPUT);
}

// ================= MAIN LOOP =================
void loop() {
  float currentPosition = get_position();
  
  // If line is lost (get_position returns -1)
  if (currentPosition < 0) {
    // If we lost the line on the left, spin left. If right, spin right.
    if (lastValidPosition < SETPOINT) motor_drive(-80, 80); 
    else motor_drive(80, -80);
    return;
  }

  // Calculate Error based on your formula: Error = Position - 45
  float error = currentPosition - SETPOINT;

  // PID Calculation
  float P = error;
  integral += error;
  float D = error - lastError;
  float correction = (Kp * P) + (Ki * integral) + (Kd * D);
  
  lastError = error;
  lastValidPosition = currentPosition; // Store for memory

  motor_drive(baseSpeed + correction, baseSpeed - correction);

  // Serial Plotter output
  if (millis() % 20 == 0) {
    Serial.print("Pos:");   Serial.print(currentPosition); Serial.print(",");
    Serial.print("Error:"); Serial.print(error);           Serial.println("");
  }
}

// ================= WEIGHTED AVG LOGIC =================
