#ifndef POLE_FIRMWARE_BASE_H
#define POLE_FIRMWARE_BASE_H

#include <Arduino.h>
// #include <map>

#include <AsyncWebSerial.h>                // Install "AsyncWebSerial" by Sessa
#include <ESPAsyncWebServer.h>             // Install "ESP Aync WebServer" and "Async TCP" by ESP32Async
#include <ESPDash.h>
#include <DFRobotDFPlayerMini.h>

using namespace dash;

enum HitState : int {START, HIT_ONCE, HIT_TWICE, HIT_THRICE, PAUSE};
enum SdMp3Titles : int {
    BEATLES_LET_IT_BE,
    BEETHOVEN_SYMPHONY_5
};


class PoleFirmwareBase {
    private:
        // Web server
        const char serialURI[11] = "/webserial";
        const char updateURI[8] = "/update";
        const char dashURI[6] = "/dash";
        const char *displayText;
        bool buzzerState = false;
        DFRobotDFPlayerMini dfPlayer;

        static void handlePush();
        void printToggleSwitches();
        void updateDashboard();

    public:
        AsyncWebServer* server = new AsyncWebServer(80);
        AsyncWebSerial webSerial;
        ESPDash dashboard = ESPDash(*server, dashURI, true);
        // Default dashboard Cards
        GenericCard<int> redButtonCard = GenericCard<int>(dashboard, "Red Button");
        GenericCard<bool> pirFrontCard = GenericCard<bool>(dashboard, "PIR front");
        GenericCard<bool> pirBackCard = GenericCard<bool>(dashboard, "PIR back");
        GenericCard<string> fsMp3Card = GenericCard<string>(dashboard, "FS mp3");
        GenericCard<string> sdMp3Card = GenericCard<string>(dashboard, "SD mp3");

        PoleFirmwareBase();
        void setup();
        void sense_loop();
        void act_loop();
        bool getHitOnce();                          // Get single hit toggle state
        bool getHitTwice();                         // Get dual hit toggle state
        bool getHitThrice();                        // Get triple hit toggle state
        void resetHitOnce();                        // Set HitOnce toggle state to false
        void resetHitTwice();                       // Set HitTwice toggle state to false
        void resetHitThrice();                      // Set HitTrice toggle state to false
        void setDisplayText(const char *newText);   // Make this text displayed on the NeoPixel
        void listFsFiles();                         // Spiffs content listed on serial monitors
        void listSdFiles();                         // SD-card content listed on serial monitors
        void playFsMp3(const char *filename);       // Play short mp3 immediately
        void playSdMp3(int);                        // Play any member of SdMp3Titles with some delay
        void toggleBuzzer() {buzzerState = !buzzerState;}
};

#endif // POLE_FIRMWARE_BASE_H
