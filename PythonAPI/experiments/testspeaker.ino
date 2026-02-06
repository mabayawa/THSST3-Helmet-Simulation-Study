#include <Arduino.h>
#include <WiFi.h>
#include <WebSocketsClient.h>
#include <ArduinoJson.h>
#include <DFRobotDFPlayerMini.h>


const char* ssid     = "DLSU ALTDSI Guest";
const char* password = "InOurHearts@2025";
const char* ws_host  = "10.0.0.126"; 
const uint16_t ws_port = 8765;

WebSocketsClient webSocket;


HardwareSerial dfSerial(1);
DFRobotDFPlayerMini player;

const int motor1 = 23;
const int motor2 = 22;


int speedLimit = 60;
int threshold = 7;

unsigned long lastStepTime = 0;
int patternIndex = 0;
bool patternActive = false;
int patternType = 0;
int pwmValue = 0;
int direction = 1;

bool audioPlaying = false;
int currentTrack = 0;
bool pendingTrackAvailable = false;
int pendingTrack = 0;

void enqueueTrack(int track);
void updateAudio();
void playTrackNow(int track);


void setup() {
  Serial.begin(115200);
  delay(1000);


  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nConnected to WiFi!");

  webSocket.begin(ws_host, ws_port, "/");
  webSocket.onEvent(wsEvent);
  webSocket.setReconnectInterval(40000);
  webSocket.enableHeartbeat(30000, 5000, 3);

  dfSerial.begin(9600, SERIAL_8N1, 16, 17);
  if (!player.begin(dfSerial)) {
    Serial.println("DFPlayer not detected!");
    while (1) delay(100);
  }
  player.volume(25);

  pinMode(motor1, OUTPUT);
  pinMode(motor2, OUTPUT);
  analogWriteResolution(motor1, 8);
  analogWriteResolution(motor2, 8);
  analogWriteFrequency(motor1, 350);
  analogWriteFrequency(motor2, 350);
  analogWrite(motor1, 0);
  analogWrite(motor2, 0);

  Serial.println("ESP32 ready for WebSocket control.");
}

void playTrackNow(int track) {
  player.play(track);
  audioPlaying = true;
  currentTrack = track;
}

void enqueueTrack(int track) {
  if (audioPlaying) {
    if (currentTrack == track) {
      return;
    }
    if (pendingTrackAvailable && pendingTrack == track) {
      return;
    }
    pendingTrack = track;
    pendingTrackAvailable = true;
    return;
  }
  playTrackNow(track);
}

void updateAudio() {
  if (!player.available()) {
    return;
  }

  uint8_t type = player.readType();
  uint16_t value = player.read();

  if (type == DFPlayerPlayFinished) {
    audioPlaying = false;
    currentTrack = 0;
    if (pendingTrackAvailable) {
      playTrackNow(pendingTrack);
      pendingTrackAvailable = false;
    }
  }
}


void wsEvent(WStype_t type, uint8_t * payload, size_t length) {
  switch(type) {
    case WStype_DISCONNECTED:
      Serial.println("[WS] Disconnected!");
      break;
    case WStype_CONNECTED:
      Serial.println("[WS] Connected to server!");
      break;
    case WStype_TEXT:
     
      StaticJsonDocument<256> doc;
      DeserializationError error = deserializeJson(doc, payload, length);
      if (error) {
        Serial.println("Failed to parse JSON!");
        return;
      }
      
      int phase = doc["phase"] | 0;
      int speed = doc["speed"] | 0;
      int speed_limit = doc["speed_limit"] | 30;
      bool overspeed = doc["overspeed"] | false;
      const char* alert = doc["alert"] | "";

      speedLimit = speed_limit;

      switch(phase) {
        case 2:
          if (overspeed) {
            enqueueTrack(2);
          }
          if (strcmp(alert, "PEDESTRIAN") == 0) {
            enqueueTrack(1);
          }
          break;

        case 3:
          if (overspeed) {
            startPattern(1);
          }
          if (strcmp(alert, "PEDESTRIAN") == 0) {
            startPattern(2); 
          }
          break;
        case 4:
          if (overspeed) {
            startPattern(1);
            enqueueTrack(2);
          }
          if (strcmp(alert, "PEDESTRIAN") == 0) {
            startPattern(3); 
            enqueueTrack(1);
          }
          break;
        default:
          writeMotors(0);
          break;
      }

      Serial.printf("Speed: %d, Limit: %d, Overspeed: %d, Alert: %s\n", speed, speed_limit, overspeed, alert);
      break;
  }
}



void loop() {
  webSocket.loop();
  updatePattern();
  updateAudio();
}


void startPattern(int type) {
  patternType = type;
  patternActive = true;
  patternIndex = 0;
  pwmValue = 0;
  direction = 1;
  lastStepTime = millis();
}

void writeMotors(int val) {
  analogWrite(motor1, val);
  analogWrite(motor2, val);
}

void updatePattern() {
  if (!patternActive) return;
  unsigned long now = millis();

  switch (patternType) {

    case 1:
      if (now - lastStepTime >= 15) {
        pwmValue += 4 * direction;
        if (pwmValue >= 255) direction = -1;
        if (pwmValue <= 0) {
          direction = 1;
          patternIndex++;
          if (patternIndex >= 2) {
            patternActive = false;
            pwmValue = 0;
          }
        }
        writeMotors(pwmValue);
        lastStepTime = now;
      }
      break;

    case 2:
      if (now - lastStepTime >= 20) {
        if (pwmValue < 255) pwmValue += 85;
        else {
          pwmValue = 0;
          patternIndex++;
          if (patternIndex >= 45) {
            patternActive = false;
            pwmValue = 0;
          }
        }
        writeMotors(pwmValue);
        lastStepTime = now;
      }
      break;

    case 3:
      if (now - lastStepTime >= 20) {
        pwmValue += 50;
        if (pwmValue >= 255) {
          pwmValue = 0;
          patternIndex++;
          if (patternIndex >= 14) {
            patternActive = false;
          }
        }
        writeMotors(pwmValue);
        lastStepTime = now;
      }
      break;
  }
}
