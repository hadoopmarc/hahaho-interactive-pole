/*
This class is an overall abstraction layer to all functions of the HaHaHo Interactive pole.
The intention of the abstraction is to lower the barrier for beginning programmers to make
creative use of the interactive pole.

The user documentation for this class is included in the demo script located in:
  hahaho-interactive-pole/src/pole-firmware-demo
*/

/* code below is the original demo to be refactored into the base class*/

/*
The redButton module uses a hardware interrupt on the input GPIO to reliably detect
pushing of the red button. After detection of a red button hit, the following
state machine applies:
START: no red button interaction is being handled
HIT_ONCE: the first interaction is detected. After hitDelayDuring has passed
  the hitOnceOn switch is toggled and the state progresses to PAUSE.
HIT_TWICE: an interaction is detected while in the HIT_ONCE state. After
  hitDelayDuring has passed, the hitTwiceOn switch is toggled and the state
  progresses to PAUSE. If another interaction is detected before
  hitDelayDuring has passed, the hitThriceOn switch is toggled and the state
  progresses to PAUSE immediately.
PAUSE: the interaction is finished. If hitDelayAfter has passed, the state
  returns to START.
*/

#include <arduino.h>                       // Only relevant for VSCode/PlatformIO Intellisense
#include <PoleFirmwareBase.h>
#include <AsyncWebSerial.h>                // Install "AsyncWebSerial" by Sessa
#include <ESPAsyncWebServer.h>             // Install "ESP Aync WebServer" and "Async TCP" by ESP32Async
#include <ESPDash.h>
#include <SPIFFS.h>

// See src/libraries/README.md for use in Arduino IDE
#include "esp32_wiring.h"
#include "mp3_player.h"
#include "secrets.h"
#include "pole_wifi.h"
#include "web_ota.h"
#include "neopixel_vertical.h"
#include "PoleFirmwareBase.h"

using namespace dash;  //For components in ESPash.h

// NeoPixel
const uint16_t matrix_width = 64; 
const uint16_t matrix_height = 8;
const uint16_t NUM_LEDS = matrix_width * matrix_height; 
uint8_t currentBrightness = 100; // Helderheid iets verhoogd voor zichtbaarheid
CRGB currentColor = CRGB::OrangeRed;

// Variables for example funtionality  ToDo: move to .ino file
int ledState = LOW;                         // State of the LED to be negated in each loop 
int webSerialCounter = 0;                   // Example output for webSerial

// Timing control
const long ledPeriod = 200;                 // Interval at which to blink (milliseconds)
unsigned long ledMillis = 0;                // Millis at the last led state change
const long serialPeriod = 5000;             // Interval at which to update the webSerial page
unsigned long serialMillis = 0;             // Millis at the last webSerial update
const long dashPeriod = 3000;               // Interval at which to update the dashboard page
unsigned long dashMillis = 0;               // Millis at the last dashboard update

// Red button
bool hitOnceOn = false;                     // Toggle state for a single hit, to be read by other modules
bool hitTwiceOn = false;                    // Toggle state for a dual hit, to be read by other modules
bool hitThriceOn = false;                   // Toggle state for a triple hit, to be read by other modules
HitState hitState = START;
unsigned long int hitDelayBefore = 100000;  // Delay in micros before finish a detection (debouncing)
unsigned long int hitDelayDuring = 500000;  // Delay in micros before completing an interaction
unsigned long int hitDelayAfter = 1500000;  // Delay in micross before accepting a new interaction
volatile bool hitButton = false;            // Flag to be set by the interrupt and cleared in loop()
volatile unsigned long hitMicros;           // Set by the interrupt only

char buffer[100];                           // Used for formatted print
char sdMp3No[11];                           // Stringified output of dfPlayer.readCurrentFileNumber()


PoleFirmwareBase::PoleFirmwareBase()
{
  displayText = "Pole firmware started!";
}

void PoleFirmwareBase::setup()
{
    esp32_wiring_setup();
    // redButton is configured as INPUT_PULLUP and wired to ground, so FALLING is the right trigger
    attachInterrupt(digitalPinToInterrupt(redButton), handlePush, FALLING);

    // Library setup voor OTA updates and webSerial monitoring
    wifi_setup(btnCredentials, btnCredsSize, &apCredentials);
    web_ota_setup(*server, &otaCredentials);
    webSerial.begin(server);

    // DFPlayer Mini Mp3 setup
    Serial2.begin(9600, SERIAL_8N1, serial2RX, serial2TX);
    if (!dfPlayer.begin(Serial2, /*isACK = */true, /*doReset = */true)) {
      Serial.println(F("Unable to begin:"));
      Serial.println(F("1.Please recheck the connection!"));
      Serial.println(F("2.Please insert the SD card!"));
      while(true);
    }
    dfPlayer.outputDevice(DFPLAYER_DEVICE_SD);  // SD card based mp3 player
    dfPlayer.volume(20);                        // Set volume value (0~30)
    setup_mp3();                                // FS based mp3 player

    // FastLED setup
    setupNeoPixel();
    setNeoPixelText(displayText);

    // Dashboard initialization
    updateDashboard();

    // Start de webserver
    (*server).begin();

    delay(5000);
}

bool PoleFirmwareBase::getHitOnce() {
  return hitOnceOn;
}

bool PoleFirmwareBase::getHitTwice() {
  return hitTwiceOn;
}

bool PoleFirmwareBase::getHitThrice() {
  return hitThriceOn;
}

void PoleFirmwareBase::resetHitOnce() {
  hitOnceOn = false;
}

void PoleFirmwareBase::resetHitTwice() {
  hitTwiceOn = false;
}

void PoleFirmwareBase::resetHitThrice() {
  hitThriceOn = false;
}

void PoleFirmwareBase::setDisplayText(const char *newText) {
  displayText = newText;
}

void PoleFirmwareBase::listFsFiles() {
  File root = SPIFFS.open("/");                       // Open root directory
  File file;                                          // File in directory
  int n = 0;

  Serial.println("SPIFFS contents:");
  while((file = root.openNextFile()))                 // Iterate through files
  {
    snprintf(buffer, sizeof(buffer), "%5d %s", file.size(), file.path());
    Serial.println(buffer);
    n++;
  }
  if (n == 0) {
    Serial.println("No files found; be sure to also upload the filesystem image!");
  }
}

void PoleFirmwareBase::listSdFiles() {
  snprintf(
    buffer, sizeof(buffer),
    "DFPlayer total files: %d, folder 1: %d",
    dfPlayer.readFileCounts(),
    dfPlayer.readFileCountsInFolder(1)
  );
  Serial.println(buffer);
}

void PoleFirmwareBase::playFsMp3(const char *filename) {
  play_mp3(filename);
}

void PoleFirmwareBase::playSdMp3(int mp3) {
  dfPlayer.playFolder(1, mp3);  // Assume all files in /01 folder on SD-card
}

void PoleFirmwareBase::sense_loop() {

  unsigned long currentMillis = millis();

  // blink internal LED
  if (currentMillis - ledMillis >= ledPeriod) {
    digitalWrite(internalLED, ledState);
    ledState = not(ledState);
    ledMillis = currentMillis;
  }

  // Update webSerial page
  if (currentMillis - serialMillis >= serialPeriod) {
    webSerial.print(webSerialCounter++);
    webSerial.loop();
    serialMillis = currentMillis;
  }

  unsigned long int diffMicros = micros() - hitMicros;
  if (hitState == START) {
    if (hitButton && diffMicros >= hitDelayBefore) {
      hitButton = false;
      hitState = HIT_ONCE;
      webSerial.println("--> HIT_ONCE");
      Serial.println("--> HIT_ONCE");
    }
  } else if (hitState == HIT_ONCE) {
    if (hitButton && diffMicros >= hitDelayBefore) {
      hitButton = false;
      hitState = HIT_TWICE;
      webSerial.println("--> HIT_TWICE");
      Serial.println("--> HIT_TWICE");
    } else if (diffMicros >= hitDelayDuring) {
      hitOnceOn = !hitOnceOn;
      hitState = PAUSE;
      printToggleSwitches();
    }
  } else if (hitState == HIT_TWICE) {
    if (hitButton && diffMicros >= hitDelayBefore) {
      hitButton = false;
      hitState = HIT_THRICE;
      webSerial.println("--> HIT_THRICE");
      Serial.println("--> HIT_THRICE");
    } else if (diffMicros >= hitDelayDuring) {
      hitButton = false;
      hitTwiceOn = !hitTwiceOn;
      hitState = PAUSE;
      printToggleSwitches();
    }
  } else if (hitState == HIT_THRICE) {
    if (diffMicros >= hitDelayDuring) {
      hitButton = false;
      hitThriceOn = !hitThriceOn;
      hitState = PAUSE;
      printToggleSwitches();
    }
  } else {  // hitState == PAUSE
    if (hitButton) {
      webSerial.println("\nTake it easy...");
      Serial.println("\nTake it easy...");
      hitButton = false;
    } else if (diffMicros >= hitDelayAfter) {
      hitState = START;
    }
  }

  // Update dashboard cards
  if (currentMillis - dashMillis >= dashPeriod) {
    updateDashboard();
    dashMillis = currentMillis;
  }
}

// All function calls should be non-blocking (do not use the delay() function)
void PoleFirmwareBase::act_loop() {
  drawScrollingText();
  if (buzzerState) {
    tone(buzzer, 440);  // Send 440 Hz sound signal...
  } else {
    noTone(buzzer);     // Stop sound...
  }
}

void PoleFirmwareBase::handlePush() {
  cli();                            // disable interrupts for making the value changes below in an atomic way
  if (!hitButton) {
    hitMicros = micros();           // the micros() value can be reliably read on entry of an ISR
    hitButton = true;
  }
  sei();
}

void PoleFirmwareBase::printToggleSwitches() {
  Serial.print("hitOnce:    ");
  Serial.println((hitOnceOn) ? "on" : "off");
  Serial.print("hitTwice:   ");
  Serial.println((hitTwiceOn) ? "on" : "off");
  Serial.print("hitThrice:  ");
  Serial.println((hitThriceOn) ? "on" : "off");
  webSerial.print("hitOnce:    ");
  webSerial.println((hitOnceOn) ? "on" : "off");
  webSerial.print("hitTwice:   ");
  webSerial.println((hitTwiceOn) ? "on" : "off");
  webSerial.print("hitThrice:  ");
  webSerial.println((hitThriceOn) ? "on" : "off");
}

void PoleFirmwareBase::updateDashboard() {
  redButtonCard.setValue(hitState);
  pirFrontCard.setValue(digitalRead(frontPIR));
  pirBackCard.setValue(digitalRead(backPIR));
  fsMp3Card.setValue("");
  int mp3No = dfPlayer.readCurrentFileNumber();
  if (mp3No >= 0) {
    snprintf(sdMp3No, sizeof(sdMp3No), "%5d", mp3No);
  } else {
    sdMp3No[0] = 0;
  }
  sdMp3Card.setValue(sdMp3No);
  dashboard.sendUpdates();
}