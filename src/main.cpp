#include <Wire.h>
#include <Adafruit_ADS1X15.h>

#define BUZZER_PIN 15

Adafruit_ADS1115 ads;  // Use default constructor (address set in begin)

bool buzzerActive = false;
unsigned long lastToggleTime = 0;
int totalBeeps = 0;
int buzzCount = 0;
bool buzzerState = false;

void callBuzzerBeeps(int n) {
  if (n <= 0 || buzzerActive) return;
  totalBeeps = n * 2;
  buzzCount = 0;
  buzzerActive = true;
  buzzerState = false;
  lastToggleTime = millis();
}

void setup() {
  Serial.begin(115200);
  //Serial1.begin(115200, SERIAL_8N1, 16, 17);  // UART to screen
  Wire.begin(21, 22);  // SDA, SCL

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, HIGH);  // Buzzer off (active LOW)

  if (!ads.begin(0x49)) {  // Set I2C address here instead of constructor
    Serial.println("Failed to initialize ADS1115.");
    while (1);
  }
  ads.setGain(GAIN_TWOTHIRDS);

  // One beep at system start
  callBuzzerBeeps(1);
}

void loop() {
  // Read A0 channel
  int16_t adc0 = ads.readADC_SingleEnded(0);
  float voltage = adc0 * 0.1875 / 1000.0;        // ADS1115: 0.1875 mV/bit
  float batteryVoltage = voltage * 10.895;       // Based on 24.02 / 2.206 ratio

  // Map voltage to % (6s2p lithium: 18.0V - 25.2V)
  int percentage = map(batteryVoltage * 1000, 18000, 25200, 0, 100);
  percentage = constrain(percentage, 0, 100);

  //Serial1.printf("RBAT:%d\n", percentage);
  Serial.printf("Robot Battery: %.3f V (%d%%)\n", batteryVoltage, percentage);

  if (percentage <= 20) {
    callBuzzerBeeps(4);
    //Serial1.println("Robot Battery Low");
  }

  // Handle buzzer timing
  if (buzzerActive && millis() - lastToggleTime >= 300) {
    lastToggleTime = millis();
    buzzerState = !buzzerState;
    digitalWrite(BUZZER_PIN, buzzerState ? LOW : HIGH);
    buzzCount++;

    if (buzzCount >= totalBeeps) {
      buzzerActive = false;
      digitalWrite(BUZZER_PIN, HIGH);
      Serial.println("Buzzer: done.");
    }
  }

  delay(1000);
}
