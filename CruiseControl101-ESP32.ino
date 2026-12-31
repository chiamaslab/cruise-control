/**************************************************************************/
/*!
    @file     CruiseControl
    @author   Cruise Control contributors
    @license  BSD (see license.txt)
*/

/**************************************************************************/
#include <Adafruit_MCP4725.h>   // DAC units from Adafruit
#include <Wire.h>               // Comes with Arduino IDE
#include <PID_v1.h>             // PID control
#include <Canbus.h>             // CAN bus control

/*-----( Declare Constants )-----*/
/*-----( Declare objects )-----*/

Adafruit_MCP4725 dac1;      // dac1 is output to DAC indicating TPP value to engine
Adafruit_MCP4725 dac2;      // dac2 is output to DAC indicating TPP value to engine


/*-----( Declare Variables )-----*/

int serialIO = 1;           // do you want serial output?  (DEBUG)
int overideAPP = LOW;       // HIGH makes it so that you can push down on the APP (gas pedal) and override the CC
String speedFrom = "PULSE"; // options: "POT" (variable resistor - pin3), "CAN" (CAN_bus), "PULSE" (pulse string - pin 7)

// PID coefficients
int pPID = 10;         //  p
int iPID = 6;          //  i
int dPID = 1;          //  d
int timePID = 200;     //  compute every 200 ms

int minAPP = 203;      // scale for PID outputs
int maxAPP = 893;      // scale for PID outputs, from 0-5v values taken to 10-bit ADC (0-1024)

double speedPulseFactor = 0.924;        // multiplier to get from pulse frequency to KPH

unsigned long serialInteval = 200;    // if in serial/DEBUG mode, report data every how often?  (ms)
unsigned long lastSerialReport = 0;   // last time the serial/DEBUG report was made  (ms)

int inPinAPP1     = 0;      // APP (pedal) variable resistor connected to analog pin 0
int inPinAPP2     = 1;      // APP (pedal) variable resistor connected to analog pin 1
int controlButton = 2;      // CC steering column stick buttons connected to analog pin 2
int powerButton   = 8;      // CC steering column POWER BUTTON  connected to digital  pin 8
int dashLightPin  = 5;      // output to dashboard indicator light 
int relayPin      = 4;      // output to the relay switching APP from pedal to CC
int speedSimPin   = 3;      // variable resistor ('POT') that simulates speed between 50 and 200 kph
int pulsePin      = 7;      // input from 0-12v hall effect sensor for speed (
int brakePin      = 6;

int valAPP1 = 0;            // variable to store the read value
int valAPP2 = 0;            // variable to store the read value

int cruisePowerState = LOW;        // is the CC "ON"?
int cruiseControlState = LOW;      // is the CC actually CONTROLLING the speed?

int powerButtonState;              // the current  reading from the POWER Button pin
int lastPowerButtonState = LOW;    // the previous reading from the POWER Button pin
 
int controlButtonAnalogValue;      // the current  reading from the CONTROL Button pin
int controlButtonReading = 0;      // CONTROL value, calculated as 0,1,2, or 3 based on voltage
int controlButtonState = 0;        // the previous calculated CONTROL value
int lastControlButtonState = -1;   // 

// the following variables are unsigned long's because the time, measured in miliseconds,
// will quickly become a bigger number than can be stored in an int.
unsigned long debounceDelay = 30;           // the debounce time; increase if the output flickers

unsigned long lastPowerDebounceTime = 0;    // the last time the Power State was toggled
unsigned long lastControlDebounceTime = 0;  // the last time the Control State was toggled

unsigned long previousTimeCheckCAN = 0;     // will store last time CAN_bus speed was updated
unsigned long intervalTimeCheckCAN = 100;   // poll the CAN_bus every 100ms for the speed

/*   frequency variables  - for measuring speed via the PULSES on pulsePin  */
float frequencyPulse;          //storing frequency
float constant = 500000;       //microseconds per half second - as we will measure half a wavelength
unsigned long durationPulse;




/*-----( PID Variables  ... for connection to PID ...  and PID setup )-----*/
double setpointPID, inputPID, outputPID;
double currentSpeedKPH = 0;

/*   output variables   */
double calculatedOutput;        // pre-scaled output
double calculatedOutputAPP1;
double calculatedOutputAPP2;

//Specify PID links and initial tuning parameters
PID myPID(&inputPID, &outputPID, &setpointPID,pPID,iPID,dPID, DIRECT);


/*-----( CAN_bus variables  ...  )-----*/
char buffer[512];  //CAN_bus data will be temporarily stored to this buffer 
String buffer2 = "";

/* OUTPUT variables to DAC */
uint32_t finalOutputDAC1 = 0;
uint32_t finalOutputDAC2 = 0;



/*----( SETUP: RUNS ONCE )----*/
void setup(void) {
  if (serialIO) {
    Serial.begin(230400);
    delay(100);
    Serial.println("Hello! \n");
  }

  // For the two Adafruit MCP4725A1 ...the address is 0x62, 0x63. (other non-Adafruit DAC required 0x61)
  dac1.begin(0x62);
  dac2.begin(0x63);

  pinMode(inPinAPP1, INPUT);           // set analog pin XX as input -  TPP
  pinMode(inPinAPP2, INPUT);           // set analog pin XX as input -  TPP
  pinMode(controlButton, INPUT);       // set analog pin XX as input -  Toyota CC stick / steering column
  pinMode(speedSimPin, INPUT);         // set analog pin XX as input -  Toyota CC stick / steering column
  pinMode(powerButton, INPUT);         // set digital pin XX as input  POWER BUTTTON  on CC stick / steering column
  pinMode(pulsePin,INPUT);             // for velocity
  pinMode(brakePin, INPUT);            // set digital pin XX as input  BRAKE button

  pinMode(relayPin, OUTPUT);           //
  digitalWrite(relayPin, LOW);         // 

  pinMode(5, OUTPUT);           //
  digitalWrite(5, LOW);         // 
  
  
  pinMode(dashLightPin, OUTPUT);  // sets the digital pin XX as output -  dashboard indicator light for cruise control


  if (speedFrom == 'CAN') {
    if(Canbus.init(CANSPEED_500)) { /* Initialise MCP2515 CAN controller at the specified speed */
      if (serialIO) {
        Serial.print("CAN_bus init OK \n");
      }
    } 
    else {
      if (serialIO) {
        Serial.print("can NOT init CAN_bus \n");
      }
    } 
  }
  
  //initialize the PID variables linked to the PID controller
  inputPID = 0;
  setpointPID = 0;

  //set some other PID parameters
  myPID.SetSampleTime(timePID);         // interval for PID computes   (ms)
  myPID.SetOutputLimits(minAPP, maxAPP);    // scale for PID outputs
  
  //turn the PID on but in MANUAL mode
  myPID.SetMode(MANUAL);

}


void loop(void) {
  if (digitalRead(brakePin) == LOW) {
    digitalWrite(relayPin, LOW);
    cruiseControlState = LOW;
    myPID.SetMode(MANUAL);
  }


  int powerButtonReading = digitalRead(powerButton); // read the input pin
  
  if (powerButtonReading != lastPowerButtonState)   {
      // reset the debouncing timer
      lastPowerDebounceTime = millis();
  }
  
  if ((millis() - lastPowerDebounceTime) > debounceDelay) {
    // whatever the reading is at, it's been there for longer than the debounce delay,
    // so take it as the actual current state:

    // if the button state has changed:
    if (powerButtonReading != powerButtonState) {
      powerButtonState = powerButtonReading;

      // only toggle the POWER if the new button state is LOW (pushed down - it is pulled high by deault/rest)
      if (powerButtonState == LOW) {
        cruisePowerState = !cruisePowerState;
        if (cruisePowerState == HIGH) {
          digitalWrite(dashLightPin, HIGH);
          Serial.print("POWER on\n");
        }
        else {
          digitalWrite(dashLightPin, LOW);
          cruiseControlState = LOW;         // faster response if this is kept here, too?
          digitalWrite(relayPin, LOW);      // faster response if this is kept here, too?
          myPID.SetMode(MANUAL);
          setpointPID = 0;
          Serial.print("POWER off\n");
        }
      }
    }
  }

  // save the reading.  Next time through the loop, it will be the lastPowerButtonState:
  lastPowerButtonState = powerButtonReading;





  // INPUT analong and then compute the current state of the CC stick control button
  controlButtonAnalogValue = analogRead(controlButton);   // read the input pin

  if (controlButtonAnalogValue > 160 && controlButtonAnalogValue < 400) {
    controlButtonReading = 1;   // RESUME/ACCEL
  }
  if (controlButtonAnalogValue > 400 && controlButtonAnalogValue < 600) {
    controlButtonReading = 2;   // SET/COAST
  }
  if (controlButtonAnalogValue > 600 && controlButtonAnalogValue < 820) {
    controlButtonReading = 3;   // CANCEL
  }
  if (controlButtonAnalogValue > 820 or controlButtonAnalogValue < 160) {
    controlButtonReading = 0;   // NO BUTTON PRESSED
  }

  if (controlButtonReading != lastControlButtonState) {
    // reset the debouncing timer
    lastControlDebounceTime = millis();
  }

  if ((millis() - lastControlDebounceTime) > debounceDelay) {
    // whatever the reading is, it's been there for longer than the debounce delay,
    // so take it as the actual current state:

    // if the button state has changed:
    if (controlButtonReading != controlButtonState) {
      controlButtonState = controlButtonReading;

      // only toggle the POWER if the new button state is LOW (pushed down - it is pulled high by deault/rest)
      if (controlButtonState == 1 && cruisePowerState == HIGH) {         //RESUME/ACCEL
        Serial.print("R/A\n");
        if (cruiseControlState == HIGH) {
          setpointPID = setpointPID + 1;
        }
        else {
          cruiseControlState = HIGH;
          setpointPID = currentSpeedKPH;   // this was commented out at some point ... what was I thinking?
          digitalWrite(relayPin, HIGH);
          myPID.SetMode(AUTOMATIC);
        }
      }
      else if (controlButtonState == 2 && cruisePowerState == HIGH) {    //SET/COAST
        Serial.print("S/C\n");        
        if (cruiseControlState == HIGH) {
          setpointPID = setpointPID - 1;
        }
        else {
          cruiseControlState = HIGH;
          setpointPID = currentSpeedKPH;
          digitalWrite(relayPin, HIGH);
          myPID.SetMode(AUTOMATIC);
        }
      }
      else if (controlButtonState == 3 && cruisePowerState == HIGH) {    //CANCEL
        cruiseControlState = LOW;
        digitalWrite(relayPin, LOW);
        Serial.print("Cancel\n");
        myPID.SetMode(MANUAL);
      }
    }
  }
  

  // save the reading.  Next time through the loop, it will be the lastControlButtonState:
  lastControlButtonState = controlButtonReading;


  // Check the accelerator pedal readings  
  valAPP1   = analogRead(inPinAPP1);                      // read the input pin
  valAPP2   = analogRead(inPinAPP2);                      // read the input pin
  
  if (cruiseControlState == LOW) {   // keep PID aware of pedal position for "bumpless transfer" on CC start
    outputPID = valAPP1;            
  }

  // CHECK THE SPEED (if time)    (poll the can bus)
  if ((speedFrom == "CAN") && (millis() - previousTimeCheckCAN) > intervalTimeCheckCAN) {
    previousTimeCheckCAN = millis();
    if (Canbus.ecu_req(VEHICLE_SPEED,buffer) == 1) {
      currentSpeedKPH = String(buffer).toInt();
    }
  }
  else if (speedFrom == "POT") {
    currentSpeedKPH = (50 + (0.150 * analogRead(speedSimPin)));
  }
  else if (speedFrom == "PULSE") {
    durationPulse=pulseIn(pulsePin, HIGH, 50000);      //read high time
    if (durationPulse == 0) {
      frequencyPulse = 0;
      currentSpeedKPH = 0;
    }
    else {
      frequencyPulse=constant/durationPulse;    //getting frequency with Ttime is in micro seconds
      currentSpeedKPH = speedPulseFactor * frequencyPulse;
    }
  }
  

  // ACTUALLY RUN THE CONTROLLER!
  inputPID = currentSpeedKPH;
  if (myPID.Compute() == 1) {
    calculatedOutput = outputPID;
  }


  if ((valAPP1 > calculatedOutput) && (overideAPP == HIGH)) {    // pedal override, if allowed
    calculatedOutput = valAPP1;
  }

  //finalOutputDAC1 = ((calculatedOutput * 0.50674 * 4) - 7.3594);
  finalOutputDAC1 = calculatedOutput * 4;
  finalOutputDAC2 = ((calculatedOutput * 0.5000 * 4) - 2.21);
  
  dac1.setVoltage(finalOutputDAC1, false);
  dac2.setVoltage(finalOutputDAC2, false);
  
  
  // DEBUG / serial output
  if (serialIO == 1) {
    if ((millis() - lastSerialReport) > serialInteval) {
      lastSerialReport = millis();

      //Serial.print(millis());
      //Serial.print(", ");
  
      Serial.print(cruisePowerState*100);
      Serial.print(", ");
      Serial.print(cruiseControlState*100);

      //Serial.print(", ");
      //Serial.print(powerButtonReading);
      //Serial.print(", ");
      //Serial.print(controlButtonState);
      //Serial.print(", ");
      //Serial.print(controlButtonAnalogValue);

      Serial.print(", ");
      Serial.print(valAPP1/10);
      //Serial.print(", ");
      //Serial.print(valAPP2);
  
      Serial.print(", ");
      Serial.print(setpointPID);      // PID target speed
      Serial.print(", ");
      Serial.print(currentSpeedKPH);  // same as inputPID
      Serial.print(", ");
      Serial.print(calculatedOutput / 10);
    
      Serial.print("\n");
    }
  }
  
}
