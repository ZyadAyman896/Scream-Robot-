#include "esp_camera.h"
#include <WiFi.h>
#include <WebServer.h>

//
// WARNING!!! PSRAM IC required for UXGA resolution and high JPEG quality
//            Ensure ESP32 Wrover Module or other board with PSRAM is selected
//            Partial images will be transmitted if image exceeds buffer size
//

// Select camera model
#define CAMERA_MODEL_AI_THINKER // Has PSRAM

#include "camera_pins.h"

// Define Access Point credentials for your robot's private network
const char* ap_ssid = "ScreamRobot_Cam";
const char* ap_pass = "12345678";

// --- Added for Yaw Servo Control (Arduino-ESP32 v2.x) ---
const int YAW_SERVO_PIN = 14;      // Safe non-camera pin on AI Thinker (avoid when using microSD)
const int YAW_SERVO_CH = 2;        // Distinct PWM channel (camera uses channel 0)
const int SERVO_FREQ = 50;         // Standard hobby servo frequency (50 Hz)
const int SERVO_RES_BITS = 12;     // 12-bit resolution (0..4095)
const int MIN_ANGLE = 20;          // Mechanical safety limit (degrees)
const int MAX_ANGLE = 160;         // Mechanical safety limit (degrees)
int currentYawAngle = 90;

WebServer servoServer(8080);       // Separate port so it doesn't clash with port 80/81 camera servers

// Convert degrees (0..180) to 12-bit PWM duty (~0.5ms to ~2.5ms pulse at 50Hz / 20ms period)
int angleToDuty(int angle) {
  angle = constrain(angle, MIN_ANGLE, MAX_ANGLE);
  float pulseMs = 0.5f + (angle / 180.0f) * 2.0f;
  float dutyFraction = pulseMs / 20.0f;
  return (int)(dutyFraction * ((1 << SERVO_RES_BITS) - 1));
}

void setYawAngle(int angle) {
  currentYawAngle = constrain(angle, MIN_ANGLE, MAX_ANGLE);
  int duty = angleToDuty(currentYawAngle);
  ledcWrite(YAW_SERVO_CH, duty);
}

// Handles requests like: http://192.168.4.1:8080/yaw?angle=95
void handleYaw() {
  if (servoServer.hasArg("angle")) {
    int targetAngle = servoServer.arg("angle").toInt();
    setYawAngle(targetAngle);
    servoServer.send(200, "text/plain", "OK yaw=" + String(currentYawAngle));
  } else {
    servoServer.send(400, "text/plain", "Missing angle parameter");
  }
}
// --------------------------------------------------------

void startCameraServer();

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(true);
  Serial.println();

  // --- Initialize Yaw Servo PWM (v2.x) ---
  ledcSetup(YAW_SERVO_CH, SERVO_FREQ, SERVO_RES_BITS);
  ledcAttachPin(YAW_SERVO_PIN, YAW_SERVO_CH);
  setYawAngle(90); // Center servo on startup
  // ---------------------------------------

  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  
  // Init with high resolution/quality if PSRAM is present
  if(psramFound()){
    config.frame_size = FRAMESIZE_UXGA;
    config.jpeg_quality = 10;
    config.fb_count = 2;
  } else {
    config.frame_size = FRAMESIZE_SVGA;
    config.jpeg_quality = 12;
    config.fb_count = 1;
  }

  // Camera init
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x", err);
    return;
  }

  sensor_t * s = esp_camera_sensor_get();
  // Drop down frame size for higher initial frame rate
  s->set_framesize(s, FRAMESIZE_QVGA);

  // Start Wi-Fi in Access Point (AP) mode
  WiFi.softAP(ap_ssid, ap_pass);
  IPAddress myIP = WiFi.softAPIP();
  
  Serial.println("");
  Serial.println("AP Wi-Fi started successfully.");

  // Start the camera server
  startCameraServer();

  // --- Start Yaw Servo HTTP Server on Port 8080 ---
  servoServer.on("/yaw", handleYaw);
  servoServer.begin();
  Serial.println("Yaw servo server listening on port 8080 (/yaw?angle=...)");
  // ------------------------------------------------

  Serial.print("Camera Ready! Connect to Wi-Fi '");
  Serial.print(ap_ssid);
  Serial.print("' and use 'http://");
  Serial.print(myIP);
  Serial.println("' to access.");
}

void loop() {
  // Handle incoming /yaw requests from Python
  servoServer.handleClient();
  delay(2);
}