#include <EEPROM.h>
#include <Arduino.h>
#include <AceButton.h>
#include <Wire.h>
using namespace ace_button;

#define speedSensorPin 3 //INT1
#define ecsButtonPin 2 //INT0
#define ledSportPin 9 //PB1
#define ledTourPin 10//PB2
#define ADDR_FRONT 0x46
#define ADDR_REAR 0x52

#define ADDR_suspensionModeEEPROM 0

#define stepsPerClick 37
#define stepPositionFront_Tour 600 //37.5*16
#define stepPositionRear_Tour 525 //37.5*14
#define stepPositionFront_Sport 0
#define stepPositionRear_Sport 0

#define stepPosition_Home -800
#define ledPWM_min 10
#define ledPWM_wait 30
#define ledPWM_done 200 

#define motorPWM_gentleDrive 255
#define motorPWM_weakDrive 160

#define speedPulseEpochLength 104  // 417 millis epoch -> 30 pulses/epoch = 30 mile/hr
#define rampPulseToStep 13  //1 pulse = 1mph,   10 pulses = 10mph -> tour mode 488 steps

byte lastButtonState = LOW;
bool ledCycle = 0;

volatile byte suspensionMode = 2; //0=sport, 1=medium, 2 = tour
volatile byte modeSet = 0;
bool suspSent = 0;
bool buttonRepeatedBool = false;
bool errorMode = false; 
int attemptCount = 0;
volatile unsigned long pulseCount = 0;
int pulseCount_Safe = 0;
int targetPositionFront = 0;
int targetPositionRear = 0;

volatile unsigned long lastUpdateTime = 0;
volatile unsigned long lastLightCycleTime = 0;
volatile unsigned long lastPulseEpoch = 0;
volatile unsigned long lastPulseTime = 0;


byte i2c_rcv = 0;               // data received from I2C bus
char serialBuf[32];
byte serialPos = 0;

AceButton button(ecsButtonPin);

void handleEvent(AceButton*, uint8_t, uint8_t);


void setup() {
  pinMode(ledTourPin, OUTPUT);
  pinMode(ledSportPin, OUTPUT);
  pinMode(ecsButtonPin, INPUT_PULLUP);
  pinMode(speedSensorPin, INPUT_PULLUP);   // INT1 pin

  delay(600); //allow power supply and children to initialize
  Serial.begin(38400);
	Wire.begin(); // join I2C bus as the master

  suspensionModeRead(); //read previous suspension mode from EEPROM, prevent unneccessary re-home

  ButtonConfig* buttonConfig = ButtonConfig::getSystemButtonConfig();
  buttonConfig->setEventHandler(handleEvent);
  buttonConfig->setFeature(ButtonConfig::kFeatureRepeatPress);
  buttonConfig->setRepeatPressDelay(3000);
  buttonConfig->setRepeatPressInterval(10000);

  initMotors(); //home and update

  attachInterrupt(digitalPinToInterrupt(speedSensorPin), speedSensorISR, CHANGE);  // Attach ISR to INT1
}

void initMotors() {
  uint8_t res = home();
  attemptCount++;
  Serial.print("home result ");
  Serial.println(res);
  while(res != 2) {
    delay(100); //keep retrying
    res = home();
    attemptCount++;
    Serial.print("home result ");
    Serial.println(res);
    if(attemptCount > 3) {
      throwError(1);
      return;
    }
  };
  attemptCount = 0;
  digitalWrite(ledTourPin, HIGH);
  digitalWrite(ledSportPin, HIGH);

  res = sendSuspensionMode();
  attemptCount++;
  Serial.print("set result ");
  Serial.println(res);
  while(res != 2) {
    delay(100); //keep retrying
    res = sendSuspensionMode();
    attemptCount++;

    Serial.print("set result ");
    Serial.println(res);
    if(attemptCount > 3) {
      throwError(2);
      return;
    }
  };
  attemptCount = 0;
}

void loop() {
  unsigned long currTime = millis();
  if(attemptCount > 3) { throwError(3);} //throw error
  handleSerial();
  if(!errorMode) {
    if(currTime > 4000) { //wait a bit at startup for LED check like rest of car
      button.check();
      handleLights();
    }
    handleSpeed(currTime);

    // if(buttonPressedBool &&  currTime - lastPressTime > 500) { //button held down
      
    //   while(button.readButton()) {delay(100);} //wait for release, and block
    //   return;
    // }

    if(suspensionMode == 2) {
      targetPositionFront = stepPositionFront_Tour;
      targetPositionRear = stepPositionRear_Tour;
    }
    else if(suspensionMode == 1) {
      int stepPositionFromSpeed = max(min(pulseCount_Safe*rampPulseToStep, stepPositionFront_Tour), stepPositionFront_Sport); //clamp
      if(stepPositionFromSpeed!=targetPositionFront || stepPositionFromSpeed!=targetPositionRear){ 
        suspSent = false; 
        Serial.print("TARGET "); 
        Serial.println(stepPositionFromSpeed);
      }
      targetPositionFront = stepPositionFromSpeed;
      targetPositionRear = stepPositionFromSpeed;
    }
    else if(suspensionMode == 0) {
      targetPositionFront = stepPositionFront_Sport;
      targetPositionRear = stepPositionRear_Sport;
    }


    if(suspensionMode == 1) {
      if(currTime - lastUpdateTime > 100 && !suspSent && modeSet==2) {
        attemptCount++;
        uint8_t res = sendSuspensionMode(); 
        if(res == 2) { 
          suspSent=true;  
          modeSet = 2;
          attemptCount = 0; 
          lastUpdateTime = currTime; 
        }
        else { delay(100); }
      }
    }
    else if((currTime - lastUpdateTime > 2500) && !suspSent && modeSet==2) {
      attemptCount++;
      uint8_t res = sendSuspensionMode(); 
      if(res == 2) { 
        suspSent=true;
        modeSet = 2;
        attemptCount = 0; 
        lastUpdateTime = currTime; 
      }
      else { delay(100); }
    }

    currTime = millis();
    if(currTime - lastUpdateTime > 2500) {modeSet = 2; }

  }
  else{
    blink(currTime);
  }
}

void handleSpeed(unsigned long currTime) {
  if((currTime - lastPulseEpoch) > speedPulseEpochLength) {
    noInterrupts();
    pulseCount_Safe = pulseCount; //swipe var out from ISR
    pulseCount = 0;  //reset pulse count for next epoch
    interrupts();
    lastPulseEpoch = currTime;

    Serial.print("PULSES: ");  Serial.println(pulseCount_Safe);
  }
}

void systemReset() {
  analogWrite(ledTourPin, 255);
  analogWrite(ledSportPin, 255);  
  initMotors();
  errorMode = false;
  while(Serial.available()){ Serial.read();  } //clear serial upon seeing any reset
  delay(100);
}

void handleSerial() {
  bool readAvailable = false;
  while (Serial.available()) {
    char c = Serial.read();
    if (serialPos == sizeof(serialBuf)-1) {
      while (Serial.available()) {  Serial.read();  }  //clear serial buffer if buffer exceeded
      serialPos = 0;
      return; //quit trying
    }
    if (c == '\n') {
      serialPos = 0;
      serialBuf[serialPos] = '\0';
      readAvailable = true;
    }
    else {
      serialBuf[serialPos] = c;
      serialPos++;
    }

    

  }
  if(readAvailable) {
    Serial.print("RCV: ");
    Serial.println(serialBuf);
    if(containsSubstring(serialBuf, "reset")) {  systemReset();  }
    else if(containsSubstring(serialBuf, "manual:")) {
      int val = extractDigits(serialBuf);
      val = max(min(val, 1000), -1000); //crop limit
      sendCommand(ADDR_FRONT, 's', val, motorPWM_gentleDrive );
      sendCommand(ADDR_REAR, 's', val, motorPWM_gentleDrive );
    }
  }

}
void handleLights() {
  byte ledPWM;
  if     (modeSet == 0){ ledPWM = ledPWM_min; }
  else if(modeSet == 1){ ledPWM = ledPWM_wait; }
  else if(modeSet == 2){ ledPWM = ledPWM_done; }
  else                 { ledPWM = 10; }
  
  byte tourOut;
  byte sportOut;
  if     (suspensionMode == 2){ tourOut = ledPWM;   sportOut = 0;      }
  else if(suspensionMode == 1){ tourOut = ledPWM;   sportOut = ledPWM; }
  else if(suspensionMode == 0){ tourOut = 0;        sportOut = ledPWM; }
  else                        { tourOut = 10;       sportOut = 10;     }
  analogWrite(ledTourPin, tourOut);
  analogWrite(ledSportPin, sportOut);
}

void blink(unsigned long currTime) {
  if(currTime - lastLightCycleTime > 700) {
    ledCycle = !ledCycle;
    analogWrite(ledTourPin,  255*ledCycle);
    analogWrite(ledSportPin, 255*ledCycle);
    lastLightCycleTime = currTime;
  }
}

void cycleSuspensionMode() {
  if(suspensionMode == 2)      { suspensionMode = 0; } 
  // else if(suspensionMode == 1) { suspensionMode = 2; } 
  else if(suspensionMode == 0) { suspensionMode = 2 ; }
  else{ suspensionMode=0; }
  suspSent=0;
  noInterrupts(); //disable interupts for a moment, just in case
  EEPROM.update(ADDR_suspensionModeEEPROM, suspensionMode); //only writes if different
  interrupts();
}

uint8_t sendSuspensionMode() {
  if(sendCommand(ADDR_FRONT, 's', targetPositionFront, motorPWM_gentleDrive ) != 2) { throwError(4); return 0;  }
  if(sendCommand(ADDR_REAR,  's', targetPositionRear,  motorPWM_gentleDrive ) != 2) { throwError(5); return 0;  }
  if(waitForReady() != 2) { throwError(6); return 0; }
  return 2;
}

uint8_t home() {
  if(sendCommand(ADDR_FRONT, 'S', stepPosition_Home, motorPWM_weakDrive ) != 2) { throwError(9);  return 0; }
  if(sendCommand(ADDR_REAR,  'S', stepPosition_Home, motorPWM_weakDrive ) != 2) { throwError(10); return 0; }
  Serial.println("BEGIN WAIT");
  if(waitForReady() != 2) {  throwError(11); return 0; }
  Serial.println("END WAIT");
  if(sendCommand(ADDR_FRONT, 'R', 0, 0 ) != 2) { }
  if(sendCommand(ADDR_REAR, 'R', 0, 0 ) != 2) { }
  Serial.println("RESET ACHIEVED");
  delay(2);
  suspSent = false;
  return 2;
}


uint8_t sendCommand(byte address, char prefix, int targetPos, byte power) {
  Wire.beginTransmission(address); // informs the bus that we will be sending data to slave device
	Wire.write(prefix);
  Wire.write(highByte(int16_t(targetPos)));
	Wire.write(lowByte(int16_t(targetPos)));
  Wire.write(power);
  Wire.write('e');
  byte wireStatus = Wire.endTransmission();       // informs the bus and the slave device that we have finished sending data
  if(wireStatus != 0) {Serial.print(wireStatus); throwError(12); return 0; } // the wire status for good is 0
  return 2;
}

uint8_t checkStatus(byte address) {
  uint8_t status = 0;
  while (Wire.available()) {Wire.read();}
  uint8_t n = Wire.requestFrom(address, (uint8_t)1);
  // unsigned long startTime = millis();
  if(n==1){
    if(Wire.available() == 1) {
      status = Wire.read();
      Serial.print("status ");
      Serial.print(address);
      Serial.print("  ");
      Serial.println(status);
    }
  }
  else {
    Serial.print("n did not equal 1, it is ");
    Serial.print(n);
    Serial.print(" and avail = ");
    Serial.println(Wire.available());
  }
  return status;
}

uint8_t waitForReady() {
  uint8_t status = 0;
  delay(10);
  unsigned long startTime = millis();
  uint8_t res1 = checkStatus(ADDR_FRONT);
  Serial.print("check ");
  Serial.print(ADDR_FRONT);
  Serial.print("  ");
  Serial.println(res1);
  uint8_t res2 = checkStatus(ADDR_REAR);
  Serial.print("check ");
  Serial.print(ADDR_REAR);
  Serial.print("  ");
  Serial.println(res2);
  while (res1 != 2  ||  res2 != 2) {
    delay(200);
    res1 = checkStatus(ADDR_FRONT);
    Serial.print("check ");
    Serial.print(ADDR_FRONT);
    Serial.print("  ");
    Serial.println(res1);
    res2 = checkStatus(ADDR_REAR);
    Serial.print("check ");
    Serial.print(ADDR_REAR);
    Serial.print("  ");
    Serial.println(res2);
    if (millis() - startTime > 8000) {
       Serial.println("TIMEOUT waiter");
       return status; //TIMEOUT !!
    }
  }
  status = 2;
  return status;
}

void throwError(int type) {
  errorMode = true;
  Serial.print("ERROR ");
  Serial.println(type);
}


void handleEvent(AceButton* /*button*/, uint8_t eventType, uint8_t /*buttonState*/) {
  switch (eventType) {
    case AceButton::kEventPressed:
      modeSet=1;
      lastUpdateTime = millis();
      Serial.println("PRESS");
      break;
    case AceButton::kEventReleased:
      if(!buttonRepeatedBool) {
        modeSet=1;
        lastUpdateTime = millis();
        cycleSuspensionMode();
        Serial.println("RELEASE");
      }
      buttonRepeatedBool = false;
      break;
    case AceButton::kEventRepeatPressed:
      if(!buttonRepeatedBool) {
        home();
        suspensionMode = 0;
        analogWrite(ledTourPin, 255);
        analogWrite(ledSportPin, 255);
        Serial.println("REPEAT TRIGGER");
      }
      buttonRepeatedBool = true;
      Serial.println("REPEAT HOLD");
      break;
  }
}

void suspensionModeRead() {
  byte tempRead = EEPROM.read(ADDR_suspensionModeEEPROM);
  suspensionMode = max(min(tempRead, 2), 0);  //safety clamp in case of cosmic modification
}

void speedSensorISR() {
  unsigned long currTime = millis();
  if(currTime - lastPulseTime > 2) { pulseCount++;   lastPulseTime = currTime; }  //only incrememnt counter if below 500hz || 200mph, debounce
}

int extractDigits(const char* input) {
  int result = 0;
  bool negative = false;

  while (*input != '\0' && *input != '\n') {
    if (*input == '-') { negative = true; }
    if (isdigit(*input)) {  result = (result * 10) + (*input - '0'); }
    input++;
  }
  return negative ? -result : result;
}

bool containsSubstring(const char* buffer, const char* search) {
  return strstr(buffer, search) != NULL;
}