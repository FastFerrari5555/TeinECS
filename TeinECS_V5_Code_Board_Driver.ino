// Arduino slave sketch

#include <Wire.h>

#define ADDR_FRONT 0x46
#define ADDR_REAR 0x52

// Define pins
#define PHASE_A 4
#define PHASE_B 9
#define PHASE_C 10
#define INH 3

#define PWM_fullDrive 255

volatile uint8_t i2c_rcv[5] = {0, 0, 0, 0, 0};               // data received from I2C bus
int16_t target = 0;
int16_t position = 0;
int16_t forceStepPosition = 0;
int16_t forceStepQueue = 0;
uint8_t currentPower = 150;

unsigned long lastStepMillis = 0;
double lastStepDelay = 5;
int lastDir = 0;

volatile uint8_t status = 0; //0 is error, 1 is working, 2 is ready

volatile int ISRQUEUE_target = 0;
// volatile int ISRQUEUE_position = 0;
volatile uint8_t ISRQUEUE_currentPower = 150;
volatile int ISRQUEUE_forceSteps = 0;
volatile bool ISRQUEUE_RESET = false;
volatile bool ISRQUEUE_WAITING = false;


// 6-step commutation sequence
const int steps[6][3] = {
  {1, 0, 0}, // A
  {1, 1, 0}, // A+B
  {0, 1, 0}, // B
  {0, 1, 1}, // B+C
  {0, 0, 1}, // C
  {1, 0, 1}  // C+A
};

void setup(){
	pinMode(PHASE_A, OUTPUT);
  pinMode(PHASE_B, OUTPUT);
  pinMode(PHASE_C, OUTPUT);
  pinMode(INH, OUTPUT);

  brake();

  TCCR2B = TCCR2B & B11111000 | B00000001; //32kHz pwm
	delay(300); //allow power supply stabilize
	Wire.begin(ADDR_REAR);     // join I2C bus as Slave with address 0x08
	Wire.onReceive(dataRcv);    // register an event handler for received data
	Wire.onRequest(dataRqst);   // register an event handler for data requests
	
	status = 2; //set Status Ready
}

void brake() {
  analogWrite(INH, 0);  //off
	digitalWrite(PHASE_A, 0);
  digitalWrite(PHASE_B, 0);
  digitalWrite(PHASE_C, 0);
	analogWrite(INH, PWM_fullDrive);  //put the brakes on

}

void loop(){
	noInterrupts();
	if(ISRQUEUE_forceSteps !=0) {
		forceStepQueue = ISRQUEUE_forceSteps;
		ISRQUEUE_forceSteps = 0;
		currentPower 			= ISRQUEUE_currentPower;
    forceStepPosition = position;
	}
	else if(ISRQUEUE_RESET) { 
		target 						= 0; 
		position 					= 0;
		currentPower 			= 0;
		forceStepQueue 		= 0;
		forceStepPosition = 0;
		lastStepMillis    = 0;
		lastStepDelay     = 5.0;
		lastDir 					= 0;
		ISRQUEUE_RESET 		= false;
	}
	else if(ISRQUEUE_WAITING){
		target 						= ISRQUEUE_target;
		currentPower 			= ISRQUEUE_currentPower;			
		ISRQUEUE_WAITING 	= false;
	}
	interrupts();
		
	if( status != 0) {
		unsigned long currTime = millis();
		unsigned long timeDelta = currTime - lastStepMillis;
		if(forceStepQueue != 0) {
			status = 1;
			int dir = sgn(forceStepQueue);
			double waitTime = computeWaitTime(dir, lastDir, timeDelta, lastStepDelay);
			uint8_t nowDelay = uint8_t(ceil(waitTime));
			if(timeDelta >= nowDelay) {
				commute(forceStepPosition + dir);
				lastStepMillis = currTime;
				lastStepDelay = waitTime;
				lastDir = dir;
				forceStepQueue = forceStepQueue - dir;
				forceStepPosition = forceStepPosition + dir;
			}
		}
		else {
			int stepDelta = target-position;
			if(stepDelta != 0) {
				status = 1;
				int dir = sgn(stepDelta);
				double waitTime = computeWaitTime(dir, lastDir, timeDelta, lastStepDelay);
				uint8_t nowDelay = uint8_t(ceil(waitTime));
				if(timeDelta >= nowDelay) {
					commute(position + dir);
					lastStepMillis = currTime;
					lastStepDelay = waitTime;
					lastDir = dir;
					position = position + dir;
				}
			}
			else { //stepDelta == 0
				status = 2; //set ready status
				if(timeDelta >= 1000) {
					brake();
				}
			}
		}
	}
}

double computeWaitTime(int dir, int lastDir, unsigned long timeDelta, double lastStepDelay) {
	double dirChangePenalty = (lastDir!=dir)*8.0;
	double stagnationPenalty = min((timeDelta-2.0)*(timeDelta>3), 5.0);
	double normalDelay = lastStepDelay-1.0;
	double waitTime = min(5.0, max(1.0 , max(normalDelay,  max(dirChangePenalty, stagnationPenalty) ) ) );
	return waitTime;
}

void commute(int newPosition) {
	int j = modulusWrap(newPosition, 6);
	analogWrite(INH, 0);
	digitalWrite(PHASE_A, steps[j][0]);
	digitalWrite(PHASE_B, steps[j][1]);
	digitalWrite(PHASE_C, steps[j][2]);
	analogWrite(INH, currentPower);
}


void dataRcv(int numBytes){
	if(numBytes == 5) {	// read all bytes received
		i2c_rcv[0] = Wire.read();
		i2c_rcv[1] = Wire.read();
		i2c_rcv[2] = Wire.read();
		i2c_rcv[3] = Wire.read();
		i2c_rcv[4] = Wire.read();

		if((i2c_rcv[0] == 's') && (i2c_rcv[4] == 'e')) { //good buffer has prefix and suffix
			ISRQUEUE_target = (int16_t)(i2c_rcv[1] << 8) + i2c_rcv[2]; //set new target position
			ISRQUEUE_currentPower = i2c_rcv[3];
			ISRQUEUE_WAITING = true;
		}
		else if((i2c_rcv[0] == 'S') && (i2c_rcv[4] == 'e')) {
			ISRQUEUE_forceSteps += (int16_t)(i2c_rcv[1] << 8) + i2c_rcv[2]; //set new target position
			ISRQUEUE_currentPower = i2c_rcv[3];
		}
		else if((i2c_rcv[0] == 'R') && (i2c_rcv[4] == 'e')) {
			ISRQUEUE_RESET = true; //set new target position
			status = 1;
		}
	}
	else {
		while(Wire.available()){
			Wire.read(); //recieved a bad buffer, so just clear it all
		}
	}
}
void dataRqst(){
	Wire.write(status); // send potentiometer position
}

int modulusWrap(int input, int mod) {
    int rem = input % mod;
    if(rem < 0) rem += mod;
    return rem;
}
int sgn(int val) {
  if( val > 0) { return 1;}
  else if( val < 0) { return -1;}
  else { return 0;}   
}