#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <QTRSensors.h>

#define LED_PIN 9
#define BUTTON_PIN 7
#define QTR_R 3
#define QTR_L 2
#define EMITTER_PIN QTR_R
#define CURVE_SENSOR A0

#define ML_IN1 13
#define ML_IN2 10
#define MR_IN1 11
#define MR_IN2 12
#define ML_PWM 6
#define MR_PWM 5
#define MD_STDBY 4

Adafruit_NeoPixel pixel = Adafruit_NeoPixel(1,LED_PIN,NEO_GRB+NEO_KHZ800);
QTRSensors qtr;

const uint8_t SensorCount = 6;
uint16_t sensorValues[SensorCount];
int threshold[SensorCount];

// Curve detection variables (A0 sensor)
int curveThreshold = 500;  // Will be calculated dynamically during calibration
int a0_min = 1023, a0_max = 0;  // For A0 calibration
bool inCurve = false;
bool lastCurveDetected = false;
#define SIDE_SENSOR_A1 A1

// Race start/end detection (A1 sensor)
int raceThreshold = 500;  // Will be calculated dynamically during calibration
int a1_min = 1023, a1_max = 0;  // For A1 calibration

// Crossing detection variables (A2-A7 QTR sensors)
bool inCrossing = false;
// Use individual sensor thresholds - already calculated per sensor in threshold[i]
float crossingMarginFactor = 0.95;  // 95% of each sensor's threshold for tighter detection


// Race start/end detection variables
enum RaceState { RACE_NOT_STARTED, RACE_RUNNING, RACE_FINISHED };
RaceState raceState = RACE_NOT_STARTED;
bool lastA1Only = false;  // Track when A1 was detected alone (not with A0)

// ===== VALORES PID CORREGIDOS =====
float Kp = 0.05;   // Aumentado de 0.02 (4x más)
float Ki = 0; // Pequeño para evitar oscilaciones
float Kd = 0.2;    // Aumentado de 0.05 (6x más)
// ==================================

// Límite para integral (anti-windup)
#define INTEGRAL_LIMIT 5000

boolean onoff = false;

uint16_t position;
float P, D, I, previousError, PIDvalue;
int error;
int lsp, rsp;
int lfspeed = 150;  // Reducido de 150 para mejor control

void setup() {
  Serial.begin(115200);
  pixel.begin();
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  
  qtr.setTypeAnalog();
  qtr.setSensorPins((const uint8_t[]){A2,A3,A4,A5,A6,A7}, 6);
  // OLD QTR sensors don't have working emitter control - emitters are always ON
  // qtr.setEmitterPin(EMITTER_PIN);  // DISABLED - doesn't work with old sensors
  pinMode(CURVE_SENSOR, INPUT);
  pinMode(SIDE_SENSOR_A1, INPUT);

  // Calibración
  Serial.println("Starting calibration...");
  unsigned long calibStartTime = millis();
  
  pixel.setPixelColor(0, pixel.Color(255, 0, 0));
  pixel.show();
  qtr.emittersOn();
  
  for (uint16_t i = 0; i < 400; i++) {
    // Calibrate QTR sensors (A2-A7)
    qtr.calibrate();
    
    // Calibrate A0 and A1 sensors during the same period
    int a0_reading = analogRead(CURVE_SENSOR);
    int a1_reading = analogRead(SIDE_SENSOR_A1);
    
    if(a0_reading < a0_min) a0_min = a0_reading;
    if(a0_reading > a0_max) a0_max = a0_reading;
    if(a1_reading < a1_min) a1_min = a1_reading;
    if(a1_reading > a1_max) a1_max = a1_reading;
    
    delay(20);  // 20ms per iteration = 8000ms (8 seconds) total
  }
  // DON'T turn emitters off - keep them ON for normal operation!
  // qtr.emittersOff();  // REMOVED - causes sensors to not work after calibration
  
  unsigned long calibEndTime = millis();
  unsigned long calibDuration = calibEndTime - calibStartTime;
  
  Serial.print("Calibration completed in ");
  Serial.print(calibDuration);
  Serial.print(" ms (");
  Serial.print(calibDuration / 1000.0, 1);
  Serial.println(" seconds)");
  
  pixel.setPixelColor(0, pixel.Color(0, 255, 0));
  pixel.show();

  // Calcular umbrales para cada grupo de sensores
  Serial.println("=== CALIBRATION RESULTS ===");
  
  // 1. QTR Sensors (A2-A7) - Individual thresholds for crossing detection
  Serial.println("QTR A2-A7 Calibration Details:");
  for (uint8_t i = 0; i < SensorCount; i++) {
    threshold[i] = (qtr.calibrationOn.minimum[i] + qtr.calibrationOn.maximum[i])/2;
    Serial.print("  A");
    Serial.print(i+2);
    Serial.print(": min=");
    Serial.print(qtr.calibrationOn.minimum[i]);
    Serial.print(" max=");
    Serial.print(qtr.calibrationOn.maximum[i]);
    Serial.print(" → threshold=");
    Serial.println(threshold[i]);
  }
  
  // 2. A0 Sensor - Curve detection threshold
  curveThreshold = (a0_min + a0_max) / 2;
  Serial.print("A0 Curve Threshold: ");
  Serial.print(curveThreshold);
  Serial.print(" (min:");
  Serial.print(a0_min);
  Serial.print(" max:");
  Serial.print(a0_max);
  Serial.println(")");
  
  // 3. A1 Sensor - Race start/end detection threshold
  raceThreshold = (a1_min + a1_max) / 2;
  Serial.print("A1 Race Threshold: ");
  Serial.print(raceThreshold);
  Serial.print(" (min:");
  Serial.print(a1_min);
  Serial.print(" max:");
  Serial.print(a1_max);
  Serial.println(")");
  Serial.println("===========================");


  delay(1000);
  pixel.setPixelColor(0, pixel.Color(0, 0, 0));
  pixel.show();

  // Motores
  pinMode(ML_IN1,OUTPUT);
  pinMode(ML_IN2,OUTPUT);
  pinMode(MR_IN1,OUTPUT);
  pinMode(MR_IN2,OUTPUT);
  pinMode(ML_PWM,OUTPUT);
  pinMode(MR_PWM,OUTPUT);
  pinMode(MD_STDBY,OUTPUT);
}

void loop() {
  handle_button();

  if(onoff){
    // ============================================
    // DEBUG MODE - Uncomment ONE of the following:
    // ============================================
    // testSensors();      // View raw sensor readings
    testDetections();   // Test detection functions (crossing, curve, race start/end)
    //robot_control();    // Normal robot operation
    // ============================================
  }else{
    motor_stop();
    I = 0;  // Resetear integral cuando se detiene
  }

  delay(10);  // Reducido de 50ms a 10ms para respuesta más rápida
}

void robot_control(){
  position = qtr.readLineWhite(sensorValues);  // Reading WHITE line
  error = 2500 - position;

  // If race is finished, stop the robot
  if(raceState == RACE_FINISHED){
    motor_stop();
    return;
  }
  
  // PRIORIDAD 0: Detectar cruces PRIMERO (antes de detectar curvas)
  // Esto se hace ANTES de detectar curvas para evitar falsos positivos
  bool isCrossing = detect_crossing();
  
  if(isCrossing){
    // En un cruce: ir recto a velocidad completa, NO detectar curvas
    motor_drive(lfspeed, lfspeed);  // Ambos motores a la misma velocidad = recto
    error = 0;  // Error cero = centrado
    previousError = 0;
    I = 0;  // Resetear integral
    return;  // Salir sin actualizar PID ni detectar curvas
  }
  
  // PRIORIDAD 1: Detectar curvas (solo si NO estamos en un cruce ni aproximándonos)
  detect_curve();
  
  // Verificar si perdió la línea (todos los sensores en negro/fondo)
  bool allSensorsOff = true;
  for(int i = 0; i < SensorCount; i++){
    if(sensorValues[i] > 200){  // Si algún sensor detecta algo de blanco
      allSensorsOff = false;
      break;
    }
  }
  
  if(allSensorsOff){
    // Girar en dirección del último error conocido
    if(previousError > 0){
      motor_drive(-200, 200);  // Giro más suave
    } else {
      motor_drive(200, -200);
    }
    I = 0;  // Resetear integral al perder la línea
    return;  // Salir sin actualizar PID
  }
    // PRIORIDAD 2: Detect race start/end using A1 sensor
  detect_race_start_end();
  
  // PRIORIDAD 3: Seguir la línea con PID (operación normal)
  PID_Linefollow(error);
}

// Detectar cruces usando los 6 sensores frontales (A2-A7)
// Los sensores A0 y A1 están 2.5cm atrás, por lo que detectan más tarde
bool detect_crossing(){
  // Contar cuántos de los 6 sensores frontales detectan línea blanca
  int frontSensorsOnWhite = 0;
  
  // Verificar A2-A7 (QTR sensors - readLineWhite() INVERTS: white=LOW, black=HIGH)
  // Usar threshold individual de cada sensor con margen de seguridad
  for(int i = 0; i < SensorCount; i++){
    int sensorThreshold = threshold[i] * crossingMarginFactor;
    if(sensorValues[i] < sensorThreshold){  // INVERTED: < means white after readLineWhite()
      frontSensorsOnWhite++;
    }
  }
  
  // Leer sensores traseros A0 y A1
  int sensorA0 = analogRead(A0);  // CURVE_SENSOR
  int sensorA1 = analogRead(A1);  // SIDE_SENSOR_A1
  
  // Detectar si los sensores traseros ven blanco (valores ALTOS - más reflexión IR)
  bool rearA0OnWhite = (sensorA0 > curveThreshold);
  bool rearA1OnWhite = (sensorA1 > raceThreshold);
  
  // INICIAR CRUCE: cuando los 6 sensores frontales detectan blanco
  if(frontSensorsOnWhite == 6 && !inCrossing){
    inCrossing = true;
    Serial.println(">>> CROSSING DETECTED - FRONT SENSORS <<<");
  }
  
  // TERMINAR CRUCE: solo cuando los sensores frontales YA salieron Y los traseros también
  // Primero verificar que los sensores frontales hayan salido del cruce
  if(inCrossing && frontSensorsOnWhite < 4 && !rearA0OnWhite && !rearA1OnWhite){
    inCrossing = false;
    Serial.println(">>> CROSSING ENDED - REAR SENSORS PASSED <<<");
  }
  
  return inCrossing;
}

void detect_curve(){
  // NO detectar curvas si estamos en un cruce
  if(inCrossing){
    lastCurveDetected = false;
    return;
  }
  
  // NO detectar curvas si estamos APROXIMÁNDONOS a un cruce
  // Contar cuántos sensores frontales ven blanco
  int frontSensorsOnWhite = 0;
  for(int i = 0; i < SensorCount; i++){
    int sensorThreshold = threshold[i] * crossingMarginFactor;
    if(sensorValues[i] < sensorThreshold){  // INVERTED: < means white after readLineWhite()
      frontSensorsOnWhite++;
    }
  }
  
  // Si 4 o más sensores frontales ven blanco, probablemente es un cruce
  // NO detectar curvas para evitar falsos positivos
  if(frontSensorsOnWhite >= 4){
    lastCurveDetected = false;
    return;
  }
  
  int curveValue = analogRead(CURVE_SENSOR);
  // Background is BLACK (low value), flags are WHITE (high value - more IR reflection)
  // Detect curve when sensor sees WHITE flag (value > threshold)
  bool curveDetected = (curveValue > curveThreshold);
  
  if(curveDetected && !lastCurveDetected){
    inCurve = !inCurve;
    Serial.print(">>> CURVE ");
    Serial.print(inCurve ? "STARTED" : "ENDED");
    Serial.print(" <<< (Value: ");
    Serial.print(curveValue);
    Serial.println(")");
  }
  
  lastCurveDetected = curveDetected;
}

// Detect race start and end using A1 sensor ONLY (not when both A0 and A1 detect)
// Race starts when A1 alone detects white, ends when A1 alone detects white again
void detect_race_start_end(){
  // DO NOT detect race start/end during crossings to avoid false triggers
  if(inCrossing){
    return;
  }
  
  // Read both rear sensors
  int sensorA0Value = analogRead(CURVE_SENSOR);
  int sensorA1Value = analogRead(SIDE_SENSOR_A1);
  
  // Both sensors detect WHITE when value is HIGH (> threshold) - more IR reflection
  bool A0OnWhite = (sensorA0Value > curveThreshold);
  bool A1OnWhite = (sensorA1Value > raceThreshold);
  
  // Only trigger when A1 detects white BUT A0 does NOT
  bool A1OnlyDetected = (A1OnWhite && !A0OnWhite);
  
  // DEBUG: Print sensor values and detection states
  static unsigned long lastDebugTime = 0;
  if(millis() - lastDebugTime > 500){  // Print every 500ms to avoid flooding
    Serial.print("A0:");
    Serial.print(sensorA0Value);
    Serial.print(" A1:");
    Serial.print(sensorA1Value);
    Serial.print(" | A0White:");
    Serial.print(A0OnWhite ? "YES" : "NO");
    Serial.print(" A1White:");
    Serial.print(A1OnWhite ? "YES" : "NO");
    Serial.print(" | A1Only:");
    Serial.print(A1OnlyDetected ? "YES" : "NO");
    Serial.print(" | State:");
    if(raceState == RACE_NOT_STARTED) Serial.println("NOT_STARTED");
    else if(raceState == RACE_RUNNING) Serial.println("RUNNING");
    else Serial.println("FINISHED");
    lastDebugTime = millis();
  }
  
  // Detect rising edge: A1 only was just detected (not previously detected)
  if(A1OnlyDetected && !lastA1Only){
    
    if(raceState == RACE_NOT_STARTED){
      // First A1-only detection: START the race
      raceState = RACE_RUNNING;
      Serial.println("====================================");
      Serial.println(">>>      RACE STARTED!        <<<");
      Serial.println("====================================");
      
      // Visual feedback: Blue LED for race start
      pixel.setPixelColor(0, pixel.Color(0, 0, 255));
      pixel.show();
      delay(100);
      pixel.setPixelColor(0, pixel.Color(0, 255, 0));
      pixel.show();
      
    } else if(raceState == RACE_RUNNING){
      // Second A1-only detection: END the race
      raceState = RACE_FINISHED;
      Serial.println("====================================");
      Serial.println(">>>      RACE FINISHED!!!      <<<");
      Serial.println("====================================");
      
      // Visual feedback: Purple/Magenta LED for race finish
      pixel.setPixelColor(0, pixel.Color(255, 0, 255));
      pixel.show();
    }
  }
  
  lastA1Only = A1OnlyDetected;
}

void PID_Linefollow(int error){
    P = error;
    I = I + error;
    D = error - previousError;
    
    // Limitar integral (anti-windup)
    if(I > INTEGRAL_LIMIT) I = INTEGRAL_LIMIT;
    if(I < -INTEGRAL_LIMIT) I = -INTEGRAL_LIMIT;
    
    float PIDvalue = (Kp * P) + (Ki * I) + (Kd * D);
    previousError = error;

    lsp = lfspeed - PIDvalue;
    rsp = lfspeed + PIDvalue;

    // Limitar velocidades
    lsp = constrain(lsp, -255, 255);
    rsp = constrain(rsp, -255, 255);
    
    motor_drive(lsp, rsp);
    
    // Debug (opcional - comentar después de ajustar)
    /*
    Serial.print("E:");
    Serial.print(error);
    Serial.print(" P:");
    Serial.print(PIDvalue);
    Serial.print(" L:");
    Serial.print(lsp);
    Serial.print(" R:");
    Serial.println(rsp);
    */
}

void motor_drive(int left, int right){
  digitalWrite(MD_STDBY, HIGH);
  
  if(left >= 0){
    digitalWrite(ML_IN1, HIGH);
    digitalWrite(ML_IN2, LOW);
    analogWrite(ML_PWM, left);
  } else {
    digitalWrite(ML_IN1, LOW);
    digitalWrite(ML_IN2, HIGH);
    analogWrite(ML_PWM, -left);
  }
  
  if(right >= 0){
    digitalWrite(MR_IN1, LOW);
    digitalWrite(MR_IN2, HIGH);
    analogWrite(MR_PWM, right);
  } else {
    digitalWrite(MR_IN1, HIGH);
    digitalWrite(MR_IN2, LOW);
    analogWrite(MR_PWM, -right);
  }
}

void motor_stop(){
  analogWrite(ML_PWM, 0);
  analogWrite(MR_PWM, 0);
  digitalWrite(MD_STDBY, LOW);
}

void handle_button(){
  static int prev_button = HIGH;
  int bot = digitalRead(BUTTON_PIN);

  if(bot == LOW && prev_button == HIGH){
    onoff = !onoff;
    if(!onoff){
      I = 0;  // Resetear integral al apagar
      // Reset race state when robot is turned off
      raceState = RACE_NOT_STARTED;
      lastA1Only = false;
    }
  }

  prev_button = bot;

  if(onoff){
    pixel.setPixelColor(0, pixel.Color(0, 255, 0));
  } else {
    pixel.setPixelColor(0, pixel.Color(255, 0, 0));
  }
  pixel.show();
}

void testDetections(){
  // TEST EMITTERS ON/OFF to see if they're working
  
  Serial.println("========================================");
  Serial.println("    EMITTER TEST - QTR SENSORS");
  Serial.println("========================================");
  
  // Test 1: Read with emitters OFF
  qtr.emittersOff();
  delay(10);
  uint16_t rawOFF[SensorCount];
  qtr.read(rawOFF);
  
  // Test 2: Read with emitters ON
  qtr.emittersOn();
  delay(10);
  uint16_t rawON[SensorCount];
  qtr.read(rawON);
  
  // Read A0 and A1
  int rawA0 = analogRead(CURVE_SENSOR);
  int rawA1 = analogRead(SIDE_SENSOR_A1);
  
  // Display comparison
  Serial.println("QTR Sensors (A2-A7) - Emitter ON vs OFF test:");
  for(int i = 0; i < SensorCount; i++){
    int difference = rawON[i] - rawOFF[i];
    Serial.print("  A");
    Serial.print(i+2);
    Serial.print(": OFF=");
    Serial.print(rawOFF[i]);
    Serial.print(" ON=");
    Serial.print(rawON[i]);
    Serial.print(" (diff=");
    Serial.print(difference);
    Serial.print(") Threshold=");
    Serial.println(threshold[i]);
  }
  
  Serial.println();
  if(rawOFF[0] == rawON[0]){
    Serial.println("*** WARNING: Emitters may not be working! ***");
    Serial.println("*** Values are IDENTICAL with emitters ON/OFF ***");
  }
  Serial.println();
  
  // A0 and A1 for reference
  Serial.print("A0 (Curve): ");
  Serial.print(rawA0);
  Serial.print(" (Threshold: ");
  Serial.print(curveThreshold);
  Serial.println(")");
  
  Serial.print("A1 (Race): ");
  Serial.print(rawA1);
  Serial.print(" (Threshold: ");
  Serial.print(raceThreshold);
  Serial.println(")");
  
  Serial.println("========================================");
  Serial.println();
  
  delay(500);
}

void testDetections_OLD(){
  // OLD COMPLEX VERSION - KEPT FOR REFERENCE
  // Read all sensors but DO NOT drive motors
  position = qtr.readLineWhite(sensorValues);
  
  // Store previous states to detect changes
  static bool prev_inCrossing = false;
  static bool prev_inCurve = false;
  static RaceState prev_raceState = RACE_NOT_STARTED;
  
  // DEBUG: Read RAW sensor values to diagnose A2-A7 issue
  uint16_t rawSensorValues[SensorCount];
  qtr.read(rawSensorValues);
  
  // Test detect_crossing
  bool crossing = detect_crossing();
  
  // Test detect_curve (only if not in crossing to match actual behavior)
  if(!inCrossing){
    detect_curve();
  }
  
  // Test detect_race_start_end
  detect_race_start_end();
  
  // === COLLISION DETECTION ===
  // Flag potential conflicts/collisions between different detection systems
  bool collision = false;
  String collisionType = "";
  
  // Collision 1: Crossing and Curve detected simultaneously
  if(inCrossing && inCurve){
    collision = true;
    collisionType = "CROSSING + CURVE";
  }
  
  // Collision 2: All three systems active (crossing, curve, and race detection)
  if(inCrossing && inCurve && (raceState != RACE_NOT_STARTED)){
    collision = true;
    collisionType = "CROSSING + CURVE + RACE_DETECTION";
  }
  
  // Collision 3: Race state change during crossing (could be problematic)
  if(inCrossing && (prev_raceState != raceState)){
    collision = true;
    collisionType = "RACE_STATE_CHANGE during CROSSING";
  }
  
  // === STATUS DISPLAY ===
  Serial.println("========================================");
  Serial.println("     DETECTION TEST - DEBUG MODE");
  Serial.println("========================================");
  
  // Show line position
  Serial.print("Line Position: ");
  Serial.print(position);
  Serial.print(" (Error: ");
  Serial.print(2500 - position);
  Serial.println(")");
  Serial.println();
  
  // === CROSSING DETECTION STATUS ===
  Serial.println("--- CROSSING DETECTION (QTR A2-A7) ---");
  Serial.print("Status: ");
  if(inCrossing){
    Serial.println("*** IN CROSSING ***");
  } else {
    Serial.println("Not in crossing");
  }
  
  // Count sensors on white (readLineWhite INVERTS: < threshold = white)
  int frontSensorsOnWhite = 0;
  for(int i = 0; i < SensorCount; i++){
    int sensorThreshold = threshold[i] * crossingMarginFactor;
    if(sensorValues[i] < sensorThreshold){  // INVERTED
      frontSensorsOnWhite++;
    }
  }
  Serial.print("Sensors on white: ");
  Serial.print(frontSensorsOnWhite);
  Serial.println("/6");
  
  // Show individual QTR sensor states with actual values
  Serial.print("QTR Sensors: [");
  for(int i = 0; i < SensorCount; i++){
    int sensorThreshold = threshold[i] * crossingMarginFactor;
    if(sensorValues[i] < sensorThreshold){  // INVERTED
      Serial.print("W");
    } else {
      Serial.print(".");
    }
    if(i < SensorCount-1) Serial.print(" ");
  }
  Serial.println("]");
  
  // Show detailed sensor values vs thresholds
  Serial.println("Detailed values (readLineWhite INVERTED output):");
  for(int i = 0; i < SensorCount; i++){
    int sensorThreshold = threshold[i] * crossingMarginFactor;
    Serial.print("  A");
    Serial.print(i+2);
    Serial.print(": RAW=");
    Serial.print(rawSensorValues[i]);
    Serial.print(" INVERTED=");
    Serial.print(sensorValues[i]);
    Serial.print(" vs ");
    Serial.print(sensorThreshold);
    Serial.print(" (");
    Serial.print(sensorValues[i] < sensorThreshold ? "WHITE" : "black");  // INVERTED
    Serial.println(")");
  }
  
  // DEBUG: Check if all RAW values are near zero (emitters might be OFF!)
  bool allRawNearZero = true;
  for(int i = 0; i < SensorCount; i++){
    if(rawSensorValues[i] > 50){  // If any sensor has significant reading
      allRawNearZero = false;
      break;
    }
  }
  if(allRawNearZero){
    Serial.println("*** WARNING: All RAW values near ZERO - EMITTERS MAY BE OFF! ***");
  }
  
  // Event detection
  if(inCrossing && !prev_inCrossing){
    Serial.println(">>> EVENT: CROSSING STARTED <<<");
  }
  if(!inCrossing && prev_inCrossing){
    Serial.println(">>> EVENT: CROSSING ENDED <<<");
  }
  Serial.println();
  
  // === CURVE DETECTION STATUS ===
  Serial.println("--- CURVE DETECTION (A0 Sensor) ---");
  int a0Value = analogRead(CURVE_SENSOR);
  Serial.print("A0 Value: ");
  Serial.print(a0Value);
  Serial.print(" (Threshold: ");
  Serial.print(curveThreshold);
  Serial.println(")");
  Serial.print("Status: ");
  if(a0Value > curveThreshold){
    Serial.print("WHITE detected - ");
  } else {
    Serial.print("Black - ");
  }
  if(inCurve){
    Serial.println("*** IN CURVE ***");
  } else {
    Serial.println("Not in curve");
  }
  
  // Event detection
  if(inCurve && !prev_inCurve){
    Serial.println(">>> EVENT: CURVE STARTED <<<");
  }
  if(!inCurve && prev_inCurve){
    Serial.println(">>> EVENT: CURVE ENDED <<<");
  }
  
  if(inCrossing){
    Serial.println("(Curve detection disabled during crossing)");
  }
  Serial.println();
  
  // === RACE START/END DETECTION STATUS ===
  Serial.println("--- RACE START/END (A1 Sensor) ---");
  int a1Value = analogRead(SIDE_SENSOR_A1);
  Serial.print("A1 Value: ");
  Serial.print(a1Value);
  Serial.print(" (Threshold: ");
  Serial.print(raceThreshold);
  Serial.println(")");
  
  bool A0OnWhite = (a0Value > curveThreshold);
  bool A1OnWhite = (a1Value > raceThreshold);
  bool A1OnlyDetected = (A1OnWhite && !A0OnWhite);
  
  Serial.print("A0 on white: ");
  Serial.println(A0OnWhite ? "YES" : "NO");
  Serial.print("A1 on white: ");
  Serial.println(A1OnWhite ? "YES" : "NO");
  Serial.print("A1 ONLY detected: ");
  Serial.println(A1OnlyDetected ? "YES" : "NO");
  
  Serial.print("Race State: ");
  if(raceState == RACE_NOT_STARTED){
    Serial.println("NOT STARTED");
  } else if(raceState == RACE_RUNNING){
    Serial.println("*** RUNNING ***");
  } else if(raceState == RACE_FINISHED){
    Serial.println("*** FINISHED ***");
  }
  
  // Event detection
  if(raceState == RACE_RUNNING && prev_raceState == RACE_NOT_STARTED){
    Serial.println(">>> EVENT: RACE STARTED <<<");
  }
  if(raceState == RACE_FINISHED && prev_raceState == RACE_RUNNING){
    Serial.println(">>> EVENT: RACE FINISHED <<<");
  }
  Serial.println();
  
  // === COLLISION/CONFLICT DETECTION ===
  if(collision){
    Serial.println("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
    Serial.println("!!!  COLLISION/CONFLICT DETECTED  !!!");
    Serial.println("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
    Serial.print("Type: ");
    Serial.println(collisionType);
    Serial.println("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
    Serial.println();
    
    // Visual warning with LED (flash red)
    for(int i = 0; i < 3; i++){
      pixel.setPixelColor(0, pixel.Color(255, 0, 0));
      pixel.show();
      delay(100);
      pixel.setPixelColor(0, pixel.Color(0, 0, 0));
      pixel.show();
      delay(100);
    }
  }
  
  Serial.println("========================================");
  Serial.println();
  
  // Update previous states
  prev_inCrossing = inCrossing;
  prev_inCurve = inCurve;
  prev_raceState = raceState;
  
  delay(300);  // Slow down for readability
}

void testSensors(){
  qtr.readCalibrated(sensorValues);
  
  // Read A0 and A1
  int a0Value = analogRead(CURVE_SENSOR);
  int a1Value = analogRead(SIDE_SENSOR_A1);
  
  // Visual bar display
  Serial.println("========== SENSOR READINGS ==========");
  
  // QTR Sensors A2-A7 (readCalibrated returns RAW calibrated values: HIGH = WHITE)
  Serial.println("QTR Sensors (A2-A7):");
  for (uint8_t i = 0; i < SensorCount; i++) {
    Serial.print("  A");
    Serial.print(i+2);
    Serial.print(": ");
    Serial.print(sensorValues[i]);
    Serial.print("\t");
    
    // Visual bar - readCalibrated() does NOT invert, so HIGH values (white) show longer bars
    int barLength = map(sensorValues[i], 0, 1000, 0, 20);  // Normal mapping for calibrated values
    Serial.print("[");
    for(int j = 0; j < 20; j++){
      if(j < barLength) Serial.print("=");
      else Serial.print(" ");
    }
    Serial.print("] ");
    
    // Show if above threshold - readCalibrated does NOT invert: HIGH = WHITE
    if(sensorValues[i] > threshold[i]){
      Serial.print("WHITE");
    } else {
      Serial.print("black");
    }
    Serial.println();
  }
  
  // A0 Sensor (Curve detection) - NOT INVERTED: HIGH = WHITE (more IR reflection)
  Serial.print("A0: ");
  Serial.print(a0Value);
  Serial.print("\t");
  // Normal bar - HIGH values (white) show longer bars
  int a0Bar = map(a0Value, 0, 1023, 0, 20);  // Normal mapping
  Serial.print("[");
  for(int j = 0; j < 20; j++){
    if(j < a0Bar) Serial.print("=");
    else Serial.print(" ");
  }
  Serial.print("] ");
  if(a0Value > curveThreshold){
    Serial.print("WHITE (Curve!)");
  } else {
    Serial.print("black");
  }
  Serial.println();
  
  // A1 Sensor (Race start/end) - NOT INVERTED: HIGH = WHITE (more IR reflection)
  Serial.print("A1: ");
  Serial.print(a1Value);
  Serial.print("\t");
  // Normal bar - HIGH values (white) show longer bars
  int a1Bar = map(a1Value, 0, 1023, 0, 20);  // Normal mapping
  Serial.print("[");
  for(int j = 0; j < 20; j++){
    if(j < a1Bar) Serial.print("=");
    else Serial.print(" ");
  }
  Serial.print("] ");
  if(a1Value > raceThreshold){
    Serial.print("WHITE (Race!)");
  } else {
    Serial.print("black");
  }
  Serial.println();
  
  Serial.println("=====================================\n");
  delay(200);  // Slow down output for readability
}

// Funciones de prueba y efectos LED
void testMotors(){
  int boton = digitalRead(BUTTON_PIN);
  digitalWrite(ML_IN1,HIGH);
  digitalWrite(ML_IN2,LOW);
  digitalWrite(MR_IN1,LOW);
  digitalWrite(MR_IN2,HIGH);
  digitalWrite(MD_STDBY, boton == 0 ? HIGH : LOW);
  analogWrite(ML_PWM,255);
  analogWrite(MR_PWM,255);
  delay(100);
}

void testButton() {
  int boton = digitalRead(BUTTON_PIN);
  if (boton == LOW) { 
    pixel.setPixelColor(0, pixel.Color(255, 255, 255));
  } else {
    pixel.setPixelColor(0, pixel.Color(0, 0, 0));
  }
  pixel.show();
}

void PlasmaPulse(uint8_t wait) {
  uint16_t i, j;
  uint8_t brightness = 10;
  for(i=0; i<pixel.numPixels(); i++) {
    pixel.setPixelColor(i, pixel.Color(255, 255, 255));
  }
  pixel.show();
  delay(wait);
  for(j=170; j>=135; --j) {
    for(i=0; i<pixel.numPixels(); i++) {
      pixel.setPixelColor(i, Wheel((i+j) & 255));
    }
    pixel.show();
    brightness -= 6;
    pixel.setBrightness(brightness);
    delay(wait);
  }
  for(j=135; j<170; j++) {
    for(i=0; i<pixel.numPixels(); i++) {
      pixel.setPixelColor(i, Wheel((i+j) & 255));
    }
    pixel.show();
    brightness += 6;
    pixel.setBrightness(brightness);
    delay(wait);
  }
  for(i=0; i<pixel.numPixels(); i++) {
    pixel.setPixelColor(i, pixel.Color(255, 255, 255));
  }
  pixel.show();
  delay(wait);
}

uint32_t Wheel(byte WheelPos) {
  if(WheelPos < 85) {
   return pixel.Color(WheelPos * 3, 255 - WheelPos * 3, 0);
  } else if(WheelPos < 170) {
   WheelPos -= 85;
   return pixel.Color(255 - WheelPos * 3, 0, WheelPos * 3);
  } else {
   WheelPos -= 170;
   return pixel.Color(0, WheelPos * 3, 255 - WheelPos * 3);
  }
}
