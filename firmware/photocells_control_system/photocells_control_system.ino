/*
PHOTOCELLS CONTROL FIRMWARE.

This firmware is written with the aim of use the gyscope-calibration set-up to preliminarly study the quality of the phonic wheel, so to understand its degree of reliability to use
it as reliable source for the measure of the angular velocity of the motor.

GOAL OF FIRMWARE: save the timestap of the photocells pulses (both rising and falling edges) and transmitt them live, via bluetooth, to the python interface on the laptop.

STATES OF THE MACHINE:
  - INITIALIZING: the bluetooth communication is initializing, the SD is initializing, the battery is checked to inspect its stability.
  - READY: everything is correctly initialized, the system is ready to start measure.
  - MEASURING: the system is recording the timestamps and is sending them to the laptop via bluetooth, contemporaneously they are saved on the SD. At the same time it controls the 
  battery-supply level and the botton pin (for emergency stops).
  - SAFETY_STOPPED: in a safety state, in case of faults: bluetooth failure, SD failure, drop of the battery-supply level, the bottom is pressed.
  - SLEEP: Bluetooth communication switched off, all the other activities not running.

HANDSHAKE STRUCTURE WITH PYTHON and WORKFLOW:

  - Python started --> WAKE UP --> System.
  - System transition from SLEPP to INITIALIZING to READY.
  - System READY --> READY --> Python.
  - Python --> displays message to user "system READY, set the motor work voltage (or type STOP MEASURING to end the session)" --> User
  - User --> types the voltage supplied at the motor (XX.X V) --> Python
  - Python --> START --> System.
  - System --> MEASURING STARTED --> Python.
  - Data transmission: it last for a pre-selected time, then System switches again to READY
  - System --> MEASURE ENDED --> Python.
  - Python --> to the user "Measuring ended, change the motor supply or stop the session" --> User.

  So on ...

  - User --> STOP MEASURE --> Python
  - Python --> STOP --> System
  - System switch off the communication, transition to SLEEP
  

*/

#include <ArduinoBLE.h>

// Pins
const int PHOTO_PIN = A5;
const int BUT_PIN = A1;
const int LED_PIN = A2;
const int SUPPLY_PIN = A7;
const int MISO_PIN = D12;
const int MOSI_PIN = D11;
const int CS_SD_PIN = D8;
const int SCLK_PIN = D13;

//States declaration
enum class SystemState {
  INITIALIZING,
  READY,
  SETTLING,
  MEASURING,
  STOPPING,
  SAFETY_STOPPED,
  SLEEP
};
//NOTE: "enum class" defined a "scope enumeration", it has nothing to do with a objected oriented class

SystemState systemState = SystemState::INITIALIZING;
//NOTE: "::" is called "scope-resolution operator"

//Stop reasons declaration

enum class StopReason {
  NONE,
  DURATION_ELAPSED,
  USER_STOP,
  SESSION_ENEDED,
  BUTTON_PRESSED,
  LOW_BATTERY,
  SD_FAILURE,
  BUFFER_OVERFLOW,
  BLUETOOTH_FAILURE
};

StopReason stopReason = StopReason::NONE;

bool ButtonController() {

}

void LEDController() {

}

void SupplyController() {

}

void BluetoothParser() {

}

void PhotocellsSignalMeter() {

}

void SDController() {
  
}

void StateMachineController() {

}

void setup() {

  pinMode(PHOTO_PIN, INPUT);
  pinMode(BUT_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(SUPPLY_PIN, INPUT);

  

}

void loop() {
  

}
