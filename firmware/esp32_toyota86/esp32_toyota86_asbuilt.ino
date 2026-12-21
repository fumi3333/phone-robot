// 2026-12-11 as-built v2.4 版
// - A=前ステアリング(GPIO16/17)、B=後ろ駆動(GPIO18/19)
// - シリアル受信を行バッファ方式＋"c," 部分一致救済で取りこぼし・先頭ゴミ混入を防止
// - ステアリングは減衰なしの digitalWrite(HIGH/LOW) 完全直流 100% フル出力
// - 単文字 'l' / 'r' も前進させずステアリングのみ 100% 出力

/**
 * ジョーゼン 1/16 トヨタ86 (JRVC015-RD) 自動運転ファームウェア v2.4 (as-built)
 */

#include <Arduino.h>
#include <string.h>

// --- ピン配置 (2026-12-22 実機配線に一致させた配置 / アプリ invertSteer=true 基準) ---
// 前(+drive)で右(GPIO18)・左(+255)で前(GPIO17)だった実測に合わせて入れ替え済み
const int PIN_DRIVE_IN1 = 17; // 走行 前進
const int PIN_DRIVE_IN2 = 16; // 走行 後退
const int PIN_STEER_IN3 = 18; // 操舵 steer<0 (右折)
const int PIN_STEER_IN4 = 19; // 操舵 steer>0 (左折)

// --- PWM 設定 (走行用 LEDC) ---
const int PWM_FREQ = 1000;    // 1kHz
const int PWM_RES  = 8;       // 8bit (0 - 255)
const int CH_DRIVE1 = 0;
const int CH_DRIVE2 = 1;

// 室内走行用 スピード上限 (常時30%程度 = 76/255、左右はdigitalWrite 100%固定)
const int MAX_DRIVE_PWM = 76;

// 通信途絶監視タイマー
unsigned long lastCmdTime = 0;
const unsigned long TIMEOUT_MS = 400;

// 車体電池電圧テレメトリ (OpenBot 互換: v,<mV>\n)
const int PIN_BATTERY_ADC = -1;
const float BATTERY_DIVIDER_RATIO = 4.0f;
unsigned long lastBatteryTx = 0;

// シリアル行受信バッファ
char rxBuf[48];
uint8_t rxLen = 0;

void pwmWrite(int pin, int ch, int duty) {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  ledcWrite(pin, duty);
#else
  ledcWrite(ch, duty);
#endif
}

void emergencyStop() {
  pwmWrite(PIN_DRIVE_IN1, CH_DRIVE1, 0);
  pwmWrite(PIN_DRIVE_IN2, CH_DRIVE2, 0);
  digitalWrite(PIN_STEER_IN3, LOW);
  digitalWrite(PIN_STEER_IN4, LOW);
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(15);

  #if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcAttach(PIN_DRIVE_IN1, PWM_FREQ, PWM_RES);
    ledcAttach(PIN_DRIVE_IN2, PWM_FREQ, PWM_RES);
  #else
    ledcSetup(CH_DRIVE1, PWM_FREQ, PWM_RES);
    ledcSetup(CH_DRIVE2, PWM_FREQ, PWM_RES);
    ledcAttachPin(PIN_DRIVE_IN1, CH_DRIVE1);
    ledcAttachPin(PIN_DRIVE_IN2, CH_DRIVE2);
  #endif

  // 操舵モーター: 減衰なしの完全直流 100% フルパワー出力
  pinMode(PIN_STEER_IN3, OUTPUT);
  pinMode(PIN_STEER_IN4, OUTPUT);

  emergencyStop();
  Serial.println("TOYOTA86_ESP32_ASBUILT_V2_4_ONLINE");
}

void setDrive(int speed) {
  speed = constrain(speed, -MAX_DRIVE_PWM, MAX_DRIVE_PWM);
  if (speed > 0) {
    pwmWrite(PIN_DRIVE_IN1, CH_DRIVE1, speed);
    pwmWrite(PIN_DRIVE_IN2, CH_DRIVE2, 0);
  } else if (speed < 0) {
    pwmWrite(PIN_DRIVE_IN1, CH_DRIVE1, 0);
    pwmWrite(PIN_DRIVE_IN2, CH_DRIVE2, -speed);
  } else {
    pwmWrite(PIN_DRIVE_IN1, CH_DRIVE1, 0);
    pwmWrite(PIN_DRIVE_IN2, CH_DRIVE2, 0);
  }
}

void setSteer(int steer) {
  if (steer < 0) {
    digitalWrite(PIN_STEER_IN3, HIGH); // 左 100% 直流フルパワー
    digitalWrite(PIN_STEER_IN4, LOW);
  } else if (steer > 0) {
    digitalWrite(PIN_STEER_IN3, LOW);
    digitalWrite(PIN_STEER_IN4, HIGH); // 右 100% 直流フルパワー
  } else {
    digitalWrite(PIN_STEER_IN3, LOW);
    digitalWrite(PIN_STEER_IN4, LOW);
  }
}

void handleLine(const char* line) {
  lastCmdTime = millis();
  const char* cPos = strstr(line, "c,");
  if (cPos != nullptr) {
    int drive = 0;
    int steer = 0;
    if (sscanf(cPos + 2, "%d,%d", &drive, &steer) == 2) {
      setDrive(drive);
      setSteer(steer);
    }
    return;
  }
  switch (line[0]) {
    case 'f': setDrive(255); setSteer(0); break;
    case 'b': setDrive(-255); setSteer(0); break;
    case 'l': setDrive(0); setSteer(-255); break;
    case 'r': setDrive(0); setSteer(255); break;
    case 's': emergencyStop(); break;
    case 'p': Serial.println("PONG"); break;
  }
}

void loop() {
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      if (rxLen > 0) {
        rxBuf[rxLen] = '\0';
        handleLine(rxBuf);
        rxLen = 0;
      }
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = ch;
    } else {
      rxLen = 0;
    }
  }

  if (millis() - lastCmdTime > TIMEOUT_MS) {
    emergencyStop();
  }

  if (PIN_BATTERY_ADC >= 0 && millis() - lastBatteryTx >= 500) {
    lastBatteryTx = millis();
    int mv = (int)(analogReadMilliVolts(PIN_BATTERY_ADC) * BATTERY_DIVIDER_RATIO);
    Serial.print("v,");
    Serial.println(mv);
  }

  delay(5);
}
