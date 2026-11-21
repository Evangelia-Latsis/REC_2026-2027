#include <Arduino.h>
#include <math.h>

//--------------------configurations-------------------------------
constexpr int NUM_BLOCKS = 4;
constexpr int SENSORS_PER_BLOCK = 5;
constexpr int NUM_SENSORS = NUM_BLOCKS * SENSORS_PER_BLOCK;

enum SensorRole { S_ENTRY = 0, S_TRAP_A, S_TRAP_B, S_BRAKE, S_EXIT};
const char* ROLE_NAMES[SENSORS_PER_BLOCK] = {"ENTRY", "TRAP_A", "TRAP_B", "BRAKE", "EXIT"};

//one thing to note HIGH -> no magnet detection, LOW -> magnetic detection
//each number represents a hall effect sensor connected to an ESP32 GPIO pin (-1 if not wired)
const int sensorPins[NUM_SENSORS] = {
  -1, 18, 15, -1, -1,    // block 0: ENTRY, TRAP_A, TRAP_B, BRAKE, EXIT
  -1, -1, -1, -1, -1,    // block 1
  -1, -1, -1, -1, -1,    // block 2
  -1, -1, -1, -1, -1     // block 3
};

//blocks that have a train in them at start-up
const bool INITIAL_OCCUPIED[NUM_BLOCKS] = {true, false, true, false};

const unsigned long debounceTime = 5000; // (microseconds)
const double Sensor_Spacing = 0.18; //spacing between sensors in meters
const unsigned long MAX_TRAP_TIME= 5000000; //(microseconda)
constexpr double TRAIN_LENGTH_M = 0.50;             // used to work out when the tail has cleared
constexpr unsigned long CLEAR_MARGIN_MS = 300;      // extra safety time before freeing a block
constexpr unsigned long DEFAULT_CLEAR_MS = 2000;    // used if the block's speed is unknown
constexpr bool STRICT_SEQUENCE = true;              // warn on out-of-order sensor events

//---------------------------------------------------
struct Block {
  bool occupied = false;
  bool clearing = false;        // train front has entered the next block, tail still in this one
  bool trapArmed = false;
  bool reachedBrake = false;
  double speed = 0;             // m/s from this block's speed trap (0 = unknown)
  unsigned long trapStartUs = 0;
  unsigned long enteredMs = 0;
  unsigned long clearAtMs = 0;
};
Block blocks[NUM_BLOCKS];

int previousStates[NUM_SENSORS]; //stores last raw sensor reading
unsigned long lastTrigger[NUM_SENSORS];

struct SensorEvent 
{
  int sensorID;
  unsigned long currentTimeUS;
};


const int MAX_EVENTS = 50;
SensorEvent events[MAX_EVENTS];
int nextEvent = 0;

//--------------------Helper Functions-------------------------------

void printBlocks() {
  Serial.print("Blocks: ");
  for (int b = 0; b < NUM_BLOCKS; b++) {
    Serial.print("B" + String(b) + ":");
    if (!blocks[b].occupied) Serial.print("--  ");
    else Serial.print(blocks[b].clearing ? "T~  " : "T   ");
  }
  Serial.println("  (T = train, ~ = tail still clearing)");
}

void warn(const String& msg) {
  Serial.println("!! WARNING: " + msg);
}

void resetBlocks() {
  for (int b = 0; b < NUM_BLOCKS; b++) {
    blocks[b] = Block();
    blocks[b].occupied = INITIAL_OCCUPIED[b];
    blocks[b].enteredMs = millis();
  }
  Serial.println("Blocks reset to initial positions");
  printBlocks();
}

unsigned long clearDelayMs(const Block& B) {
  if (B.speed > 0.05) return (unsigned long)(TRAIN_LENGTH_M / B.speed * 1000.0) + CLEAR_MARGIN_MS;
  return DEFAULT_CLEAR_MS;
}

// ------------------------------ Sensor events ------------------------------
void recordEvent(int sensorIndex, unsigned long currentTimeUS)
{
  
  int b = sensorIndex / SENSORS_PER_BLOCK;
  int role = sensorIndex % SENSORS_PER_BLOCK;
  unsigned long currentTimeMS = millis();
  Block& B = blocks[b];

  //store our event
  events[nextEvent].sensorID = sensorIndex;
  events[nextEvent].currentTimeUS = currentTimeMS;

  //move to the next storage location, wrapping around if we readch the end of the array
  nextEvent = (nextEvent + 1) % MAX_EVENTS;

  Serial.println("Sensor " + String(sensorIndex) + " (block " + String(b) + " " + ROLE_NAMES[role] + ") at " + String(currentTimeUS / 1000.0, 3) + " ms");

  switch (role) 
  {

    case S_ENTRY: 
    {
      int prev = (b + NUM_BLOCKS - 1) % NUM_BLOCKS;
      if (B.occupied) {
        warn("COLLISION RISK - train entered occupied block " + String(b));
        return;
      }
      if (!blocks[prev].occupied && STRICT_SEQUENCE) {
        warn("train entered block " + String(b) + " but block " + String(prev) + " was empty");
      }
      B.occupied = true;
      B.clearing = false;
      B.trapArmed = false;
      B.reachedBrake = false;
      B.speed = 0;
      B.enteredMs = currentTimeMS;

      // train front has left the previous block; free the block once tail is out
      if (blocks[prev].occupied)
      {
        blocks[prev].clearing = true;
        blocks[prev].clearAtMs = currentTimeMS + clearDelayMs(blocks[prev]);
      }
      printBlocks();
      break;
    }

    case S_TRAP_A:
      if (!B.occupied && STRICT_SEQUENCE) warn("sensor fired in empty block " + String(b));
      B.trapStartUs = currentTimeUS;
      B.trapArmed = true;
      break;

    case S_TRAP_B:
    {
      if (!B.occupied && STRICT_SEQUENCE) warn ("sensor fired in empty block" + String(b));
      if (!B.trapArmed)
      {
        Serial.println("TRAP_B fired without TRAP_A - no speed calculation");
        break;
      }
      B.trapArmed = false;
      unsigned long deltaUS = currentTimeUS - B.trapStartUs;

      if (deltaUS == 0 || deltaUS > MAX_TRAP_TIME)
      {
        Serial.println("Trap time out of range");
        break;
      }

      B.speed = Sensor_Spacing / (deltaUS / 1000000.0);
      Serial.println("Block " + String(b) + " speed: " + String(B.speed, 2) + " m/s");
      break;
    }

    case S_BRAKE:
      if (!B.occupied && STRICT_SEQUENCE) warn("sensor fired in empty block " + String(b));
      B.reachedBrake = true;
      break;
    
    case S_EXIT:
    if (!B.occupied && STRICT_SEQUENCE) warn("sensor fired in empty block " + String(b));
    break;

  }
}

//Free up blcoks when the trains tail passes
void updateBlocks(unsigned long timeStampMs) {
  for (int b = 0; b < NUM_BLOCKS; b++) {
    Block& B = blocks[b];
    if (B.clearing && (long)(timeStampMs - B.clearAtMs) >= 0) {
      B.occupied = false;
      B.clearing = false;
      B.reachedBrake = false;
      B.speed = 0;
      Serial.println("Block " + String(b) + " cleared");
      printBlocks();
    }
  }
}

// ------------------------------ Setup and main loop -------------------------------
void setup() {
  Serial.begin(115200);

  //initialize all the sensors
  for (int i = 0; i < NUM_SENSORS; i++)
  {
    previousStates[i] = HIGH;
    lastTrigger[i] = 0;
    if (sensorPins[i] >= 0)
    {
      pinMode(sensorPins[i], INPUT_PULLUP);
      previousStates[i] = digitalRead(sensorPins[i]);
    }
  }

  Serial.println("Tracking has started");
  resetBlocks();
}

void loop() 
{

  //loop through all the sensors
  for (int i = 0; i < NUM_SENSORS; i++)
  {
    if (sensorPins[i] < 0) continue;

    int reading = digitalRead(sensorPins[i]);

    //(HIGH -> LOW)
    if (reading == LOW && previousStates[i] == HIGH)
    {
      unsigned long currentime = micros();
      if (currentime - lastTrigger[i] >= debounceTime)
      {
        lastTrigger[i] = currentime;
        recordEvent(i, currentime);
      }
    }
    
    previousStates[i] = reading;
  }

  updateBlocks(millis());
}