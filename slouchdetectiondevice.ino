/*
  created 18 Nov 2025
  by Osato Aziegbe
*/

#include <ArduinoBLE.h>

//-------------------------------------------------------------
// BLE SERVICE AND CHARACTERISTICS
//-------------------------------------------------------------

BLEService SlouchService("ca3409a1-59a5-4f56-a996-93317948590c");

// Slouch state: 0 = upright, 1 = slouching
BLEUnsignedCharCharacteristic Slouching("c6d2b60b-8778-4487-9a0f-70ee69b62f6b",BLERead | BLENotify);

// Phone writes commands:
//   "CALIBRATE"  -> Arduino runs calibration routine
//   "SETBASE:XXXX" -> phone sends stored baseline
BLEStringCharacteristic Calibration_Start("40b4fc1f-9214-465d-af9a-9a6c5abc5375",BLEWrite, 20);

// Arduino sends back messages:
//   "CAL_DONE:XXXX"
//   "STATUS:SLOUCH"
//   "STATUS:GOOD"
//   "FLEX:XXXX"
BLEStringCharacteristic Calibration_cmds("aeba53e9-fd2f-4e93-add7-baef94138b10",BLERead | BLENotify, 50);

//-------------------------------------------------------------
// HARDWARE SETUP
//-------------------------------------------------------------

const int Flex1 = A3;
const int Flex2 = A6;

const int motor_pin1 = 6;
const int motor_pin2 = 5;

//-------------------------------------------------------------
// CALIBRATION VALUES
//-------------------------------------------------------------

int uprightBaseline = 0;
int slouchOffset = 100;   // threshold above baseline

bool calibrated = false;

//-------------------------------------------------------------
// FILTER + SLOUCH LOGIC
//-------------------------------------------------------------

float filtered1 = 0;
float filtered2 = 0;
float alpha = 0.2;  // smoothing factor

unsigned long slouchStartTime = 0;
unsigned long slouchDelay = 5000;

bool slouchingBool = false;
bool wasConnected = false;

bool slouchEventActive = false;
int slouchCount = 0;

//-------------------------------------------------------------
// SETUP
//-------------------------------------------------------------

void setup() {
  Serial.begin(9600);

  pinMode(Flex1, INPUT);
  pinMode(Flex2, INPUT);
  pinMode(motor_pin1, OUTPUT);
  pinMode(motor_pin2, OUTPUT);

  analogReadResolution(12);

  //---------------------------------------------------------
  // START BLE
  //---------------------------------------------------------

  if (!BLE.begin()) {
    Serial.println("BLE startup failed!");
    while (1);
  }

  BLE.setLocalName("Slouch Detection Device");
  BLE.setAdvertisedService(SlouchService);

  SlouchService.addCharacteristic(Slouching);
  SlouchService.addCharacteristic(Calibration_Start);
  SlouchService.addCharacteristic(Calibration_cmds);

  BLE.addService(SlouchService);

  BLE.advertise();
  Serial.println("BLE active. Waiting for phone...");
}

//-------------------------------------------------------------
// MAIN LOOP
//-------------------------------------------------------------

void loop() {

  BLEDevice central = BLE.central();
  bool isConnected = central && central.connected();

  if (isConnected && !wasConnected) {
    Serial.print("Connected to: ");
    Serial.println(central.address());
  }
  if (!isConnected && wasConnected) {
    Serial.println("Phone disconnected.");
  }
  wasConnected = isConnected;

  //---------------------------------------------------------
  // BLE CALIBRATION COMMAND FROM PHONE
  //---------------------------------------------------------

  if (Calibration_Start.written()) {
    String cmd = Calibration_Start.value();
    Serial.print("Phone sent: ");
    Serial.println(cmd);

    if (cmd == "CALIBRATE") {
      performCalibration();
    }

    if (cmd.startsWith("SETBASE:")) {
      int newBase = cmd.substring(8).toInt();
      uprightBaseline = newBase;
      calibrated = true;

      String msg = "CAL_DONE:";
      msg += uprightBaseline;
      Calibration_cmds.writeValue(msg);

      Serial.print("Baseline set from phone: ");
      Serial.println(uprightBaseline);
    }
  }

  //---------------------------------------------------------
  // BACKUP CALIBRATION (SERIAL 'c')
  //---------------------------------------------------------
  if (Serial.available()) {
    char key = Serial.read();
    if (key == 'c') {
      Serial.println("Serial calibration triggered.");
      performCalibration();
    }
  }

  //---------------------------------------------------------
  // WARNING
  //---------------------------------------------------------

  if (!calibrated) {
    Serial.println("Not calibrated. Use phone or press 'c'.");
    delay(500);
    return;
  }

  //---------------------------------------------------------
  // READ AND FILTER FLEX SENSORS
  //---------------------------------------------------------

  int raw1 = analogRead(Flex1);
  int raw2 = analogRead(Flex2);

  filtered1 = alpha * raw1 + (1 - alpha) * filtered1;
  filtered2 = alpha * raw2 + (1 - alpha) * filtered2;

  int flex_avg = (filtered1 + filtered2) / 2;

  //---------------------------------------------------------
  // 5-SECOND SLOUCH PERSISTENCE
  //---------------------------------------------------------

  bool aboveThreshold = (flex_avg < (uprightBaseline - slouchOffset));

  if (aboveThreshold) {
    if (slouchStartTime == 0) slouchStartTime = millis();

    if (millis() - slouchStartTime >= slouchDelay) {
      slouchingBool = true;
    }
  } else {
    slouchingBool = false;
    slouchStartTime = 0;
  }
  
  //---------------------------------------------------------
  // SLOUCH EVENT DETECTION
  //---------------------------------------------------------

  if (slouchingBool && !slouchEventActive) {
    slouchEventActive = true;
    slouchCount++;
    Serial.println("Slouch Event STARTED");
    Serial.print("Slouch Count: ");
    Serial.println(slouchCount);

    // notify phone event start
    String ev = "EVENT:" + String(slouchCount);
    Calibration_cmds.writeValue(ev);
    Slouching.writeValue((unsigned char)1);
  }

  else if (!slouchingBool && slouchEventActive) {
    slouchEventActive = false;
    Serial.println("Slouch Event ENDED");

    // notify phone posture returned to good
    Slouching.writeValue((unsigned char)0);
  }

  //---------------------------------------------------------
  // MOTOR CONTROL
  //---------------------------------------------------------
  digitalWrite(motor_pin1, slouchingBool ? HIGH : LOW);
  digitalWrite(motor_pin2, slouchingBool ? HIGH : LOW);

  //---------------------------------------------------------
  // SEND BLE UPDATES TO PHONE
  //---------------------------------------------------------
  if (isConnected) {

    Slouching.writeValue((unsigned char)slouchingBool);

    String msg = "STATUS:";
    msg += (slouchingBool ? "SLOUCH" : "GOOD");
    msg += "|FLEX:";
    msg += flex_avg;
    msg += "|BASE:";
    msg += uprightBaseline;

    Calibration_cmds.writeValue(msg);
  }

  //---------------------------------------------------------
  // SERIAL OUTPUT
  //---------------------------------------------------------
  Serial.print("Flex Avg: ");
  Serial.print(flex_avg);
  Serial.print(" | Baseline: ");
  Serial.print(uprightBaseline);
  Serial.print(" | ");
  Serial.println(slouchingBool ? "SLOUCHING" : "GOOD");
  BLE.poll();
  delay(60);
}

//-------------------------------------------------------------
// CALIBRATION ROUTINE
//-------------------------------------------------------------

void performCalibration() {

  Calibration_cmds.writeValue("CALIBRATION_RUNNING");
  Serial.println("Calibrating in 2 seconds...");
  delay(2000);

  long sum = 0;
  for (int i = 0; i < 50; i++) {
    sum += (analogRead(Flex1) + analogRead(Flex2)) / 2;
    delay(20);
  }

  uprightBaseline = sum / 50;
  calibrated = true;

  String msg = "CAL_DONE:";
  msg += uprightBaseline;
  Calibration_cmds.writeValue(msg);

  Serial.print("Calibration complete. New baseline: ");
  Serial.println(uprightBaseline);
}
