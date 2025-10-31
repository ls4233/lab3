#include <Wire.h>
#include <SD.h>
#include <SPI.h>


// Time variables
const float dt = 1.0; // Minutes
const int t_end = 900; // Matching plots on the paper
const int N = (t_end / dt) + 1;

// Initialize variable arrays
float dQ, dG, dI;
float Q[N];
float G[N];
float I[N];

// Counter
int k = 0;

//Meal, bolus variables
const float D_meal = 1000.0;   // mg/min during meal
const float D_rest = 0.0;
const float D_bolus = 15;
const int t_bolus[] = {10}; // Beginning of meal
const int num_bolus = sizeof(t_bolus) / sizeof(t_bolus[0]);
const int deliverBasal = 0;
const float basalRate = 0.5;

// PID controller gains
float glucose_error = 0.0;
float prev_glucose_error = 0.0;
float sum_glucose_error = 0.0;
const float P_pid = 0.06;
const float I_pid = 0.0004;
const float D_pid = 0.09;
float pump_storage = 1e9; // Default, effectively inf

// Bonus variables: pump clamped at 50 units Insulin
// const float P_pid = 0.01;
// const float I_pid = 0.0001;
// const float D_pid = 0.3;
// float pump_storage = 50; // To run bonus question

// Non-diabetic model
// float beta = 20;
// float eta = 4.086;
// float gam = 40;
// float R0 = 2.1;
// float E = 1e-3;
// float S = 3.06e-3;
// float kq = .098;
// float Imax = .28;
// float alpha = 1e4;
// float ki = .01;

// Diabetic model
float beta = 10;
float eta = 4.641;
float gam = 25;
float R0 = 2.5;
float E = 2.5e-3;
float S = 1.14e-3;
float kq = .026;
float Imax = .93;
float alpha = 1e4;
float ki = .06;

const int chipSelect = 4;
File glucoseSystem;

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  Serial.println("Initializing...");

  while (!Serial) {
    ; // wait for serial port to connect. Needed for native USB port only
  }

  SD.begin(chipSelect);
  if (!SD.begin(chipSelect)) {
    Serial.println("SD not found ");
    return;
  }
  Serial.println("SD found");

  File glucoseSystem = SD.open("gluSys.txt", FILE_WRITE);
  if (glucoseSystem){
    glucoseSystem.println("Q \t G \t I");
    glucoseSystem.close();
  }
  else {
    Serial.println("error opening gluSys.txt");
    return;
  }

  // Non-diabetic model initial conditions
  // Q[0] = 0;
  // G[0] = 70.86
  // I[0] = 9.36

  // Diabetic model initial conditions
  Q[0] = 0;
  G[0] = 162.96;
  I[0] = 11.26;

}

void loop() {


  if (k >= N - 1) {
    delay(5000);
    return;
  }

  float D = 0.0;
  // Meal intake between 10 and 25 minutes
  if (k > 10 && k < 25) {
    D = D_meal;
  } else {
    D = D_rest;
  }

  if (deliverBasal == 1 && k > t_bolus[1]) {
    I[k] = I[k] + basalRate;
  }

  // Differential equations for Q, G, I (12 pts)
  dQ = ((-beta * Q[k]) + (eta * D)) / (pow(gam, 2) + pow(Q[k], 2));
  dG = R0 - (E + S * I[k]) * G[k] + (kq * Q[k]);
  dI = Imax * (pow(G[k], 2) / (alpha + pow(G[k], 2))) - (ki * I[k]);

  // Bolus control (5 pts) (CHANGE TIMING IN INITIALIZAION)
  for (int i = 0; i < num_bolus; i++) {
    if (k == t_bolus[i]) { // Allowed for multiple bolus times
      I[k] += D_bolus;
    }
  }
  
  // PID control (7 pts)

  // PID variable calculations
  prev_glucose_error = glucose_error;
  glucose_error = G[k] - G[0];
  sum_glucose_error += glucose_error;
  float deriv_glucose_error = (glucose_error - prev_glucose_error) / dt;


  float pid_raw = P_pid * glucose_error + I_pid * sum_glucose_error + D_pid * deriv_glucose_error;
  float pid = max(0.0f, pid_raw);

  // Bonus application (CHANGE VARIABLES IN INITIALIZATION)
  pump_storage -= pid;
  if (pump_storage < 0.0) {
    pid = 0.0;
  }

  // Euler update
  Q[k + 1] = Q[k] + dt * dQ;
  G[k + 1] = G[k] + dt * dG;
  I[k + 1] = I[k] + dt * (dI + pid);

  // Increment counter
  k++;
  // delay(100); Pause for easier debugging

  Serial.print(Q[k]);
  Serial.print("\t");
  Serial.print(G[k]);
  Serial.print("\t");
  Serial.print(I[k]);
  Serial.println("\t");
  delay(50); // For plotter visualization

//  File glucoseSystem = SD.open("gluSys.txt", FILE_WRITE);
//   if (glucoseSystem) {
//     glucoseSystem.print(Q[k]);
//     glucoseSystem.print("\t");
//     glucoseSystem.print(G[k]);
//     glucoseSystem.print("\t");
//     glucoseSystem.println(I[k]);
//     glucoseSystem.close();
//   }
//   else {
//     Serial.println("error opening gluSys.txt");
//     return;
//   }

}
