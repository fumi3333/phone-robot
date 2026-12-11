// 2026-12-11 as-built v2.3 版
// - A=前ステアリング(GPIO16/17)、B=後ろ駆動(GPIO18/19)
// - シリアル受信を行バッファ方式＋"c," 部分一致救済で取りこぼし・先頭ゴミ混入を防止
// - ステアリングに Peak & Hold PWM 制御（切り始め180msは255フル出力でバネを押し切り、その後175で保持）を導入し、
//   2モーター同時駆動時の電池電圧ドロップと MX1508 の過熱保護落ちを抑えて駆動モーターのトルクを確保

/**
 * ジョーゼン 1/16 トヨタ86 (JRVC015-RD) 自動運転ファームウェア v2.3 (as-built)
 */

#include <Arduino.h>
#include <string.h>

// --- ピン配置 (ESP32-WROOM-32 安全ピン) ---
const int PIN_DRIVE_IN1 = 18; // 走行 前進 (ドライバ IN3 に接続)
const int PIN_DRIVE_IN2 = 19; // 走行 後退 (ドライバ IN4 に接続)
const int PIN_STEER_IN3 = 16; // 操舵 左折 (ドライバ IN1 に接続)
const int PIN_STEER_IN4 = 17; // 操舵 右折 (ドライバ IN2 に接続)

// --- PWM 設定 (LEDC) ---
const int PWM_FREQ = 1000;    // 1kHz
const int PWM_RES  = 8;       // 8bit (0 - 255)
const int CH_DRIVE1 = 0;
const int CH_DRIVE2 = 1;
const int CH_STEER1 = 2;
const int CH_STEER2 = 3;

// 室内走行用 スピード上限 (最大255フルパワー)
const int MAX_DRIVE_PWM = 255;

// ステアリング Peak & Hold 設定
const int STEER_PEAK_PWM = 255;            // 切り始めフルパワー (100%)
const int STEER_HOLD_PWM = 175;            // 押し切り後の保持パワー (約69%)
const unsigned long STEER_PEAK_MS = 180;   // フルパワー維持時間 [ms]

int currentSteerDir = 0;                   // -1: 左, 0: 中立, +1: 右
unsigned long steerChangedAt = 0;
bool steerInHold = false;

// 通信途絶監視タイマー
unsigned long lastCmdTime = 0;
const unsigned long TIMEOUT_MS = 400;

// 車体電池電圧テレメトリ (OpenBot 互換: v,<mV>\n)
// 分圧抵抗を接続したら PIN_BATTERY_ADC を 34 等に変更して有効化する (未接続時は -1)
const int PIN_BATTERY_ADC = -1;
const float BATTERY_DIVIDER_RATIO = 4.0f; // 例: 30kΩ + 10kΩ 分圧なら 4.0
unsigned long lastBatteryTx = 0;

// シリアル行受信バッファ
char rxBuf[48];
uint8_t rxLen = 0;

// LEDC 出力ヘルパー: core 3.x の ledcWrite はピン番号、2.x はチャンネル番号を取る
void pwmWrite(int pin, int ch, int duty) {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  ledcWrite(pin, duty);
#else
  ledcWrite(ch, duty);
#endif
}

void applySteerPwm(int dir, int duty) {
  duty = constrain(duty, 0, 255);
  if (dir < 0) {
    pwmWrite(PIN_STEER_IN3, CH_STEER1, duty);
    pwmWrite(PIN_STEER_IN4, CH_STEER2, 0);
  } else if (dir > 0) {
    pwmWrite(PIN_STEER_IN3, CH_STEER1, 0);
    pwmWrite(PIN_STEER_IN4, CH_STEER2, duty);
  } else {
    pwmWrite(PIN_STEER_IN3, CH_STEER1, 0);
    pwmWrite(PIN_STEER_IN4, CH_STEER2, 0);
  }
}

void emergencyStop() {
  pwmWrite(PIN_DRIVE_IN1, CH_DRIVE1, 0);
  pwmWrite(PIN_DRIVE_IN2, CH_DRIVE2, 0);
  currentSteerDir = 0;
  steerInHold = false;
  applySteerPwm(0, 0);
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(15);

  // 走行・操舵モーター: LEDC PWM
  #if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcAttach(PIN_DRIVE_IN1, PWM_FREQ, PWM_RES);
    ledcAttach(PIN_DRIVE_IN2, PWM_FREQ, PWM_RES);
    ledcAttach(PIN_STEER_IN3, PWM_FREQ, PWM_RES);
    ledcAttach(PIN_STEER_IN4, PWM_FREQ, PWM_RES);
  #else
    ledcSetup(CH_DRIVE1, PWM_FREQ, PWM_RES);
    ledcSetup(CH_DRIVE2, PWM_FREQ, PWM_RES);
    ledcSetup(CH_STEER1, PWM_FREQ, PWM_RES);
    ledcSetup(CH_STEER2, PWM_FREQ, PWM_RES);
    ledcAttachPin(PIN_DRIVE_IN1, CH_DRIVE1);
    ledcAttachPin(PIN_DRIVE_IN2, CH_DRIVE2);
    ledcAttachPin(PIN_STEER_IN3, CH_STEER1);
    ledcAttachPin(PIN_STEER_IN4, CH_STEER2);
  #endif

  emergencyStop();
  Serial.println("TOYOTA86_ESP32_ASBUILT_V2_3_ONLINE");
}

// 走行モーター制御 (speed: -255 〜 +255)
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

// 操舵モーター制御 (steer: 負=左, 正=右, 0=中立)
// Peak & Hold: 切り始め 180ms は 255 フル出力でバネを押し切り、その後 175 に落として電流飽和を防ぐ
void setSteer(int steer) {
  int nextDir = (steer < 0) ? -1 : ((steer > 0) ? 1 : 0);
  if (nextDir == 0) {
    currentSteerDir = 0;
    steerInHold = false;
    applySteerPwm(0, 0);
    return;
  }
  unsigned long now = millis();
  if (nextDir != currentSteerDir) {
    currentSteerDir = nextDir;
    steerChangedAt = now;
    steerInHold = false;
    applySteerPwm(nextDir, STEER_PEAK_PWM);
  } else if (now - steerChangedAt >= STEER_PEAK_MS) {
    steerInHold = true;
    applySteerPwm(nextDir, STEER_HOLD_PWM);
  } else {
    applySteerPwm(nextDir, STEER_PEAK_PWM);
  }
}

void handleLine(const char* line) {
  lastCmdTime = millis();
  // 万一先頭に改行なし単文字が残って "sc,255,0" 等になっても "c," を救済する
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
    case 'f': setDrive(180); setSteer(0); break;
    case 'b': setDrive(-180); setSteer(0); break;
    case 'l': setDrive(180); setSteer(-255); break;
    case 'r': setDrive(180); setSteer(255); break;
    case 's': emergencyStop(); break;
  }
}

void loop() {
  // 1. 改行まで1行溜めてから確実にパースする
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

  // 2. ステアリング Peak -> Hold 自動移行
  if (currentSteerDir != 0 && !steerInHold && (millis() - steerChangedAt >= STEER_PEAK_MS)) {
    steerInHold = true;
    applySteerPwm(currentSteerDir, STEER_HOLD_PWM);
  }

  // 3. フェイルセーフ監視 (通信途絶時は即停止)
  if (millis() - lastCmdTime > TIMEOUT_MS) {
    emergencyStop();
  }

  // 4. 車体電池電圧テレメトリ (分圧抵抗接続時のみ 500ms 周期で送信)
  if (PIN_BATTERY_ADC >= 0 && millis() - lastBatteryTx >= 500) {
    lastBatteryTx = millis();
    int mv = (int)(analogReadMilliVolts(PIN_BATTERY_ADC) * BATTERY_DIVIDER_RATIO);
    Serial.print("v,");
    Serial.println(mv);
  }

  delay(5);
}
