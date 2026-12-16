/*
 * Arduino Nano Actuator Sub-Controller Firmware
 * ==============================================
 * Board: Arduino Nano (ATmega328P / ATmega328P Old Bootloader)
 *
 * Jalur Komunikasi:
 * - Menerima instruksi via Hardware Serial (RX Pin D0, TX Pin D1) @ 115200 baud
 *   terhubung ke ESP32 Control (TX2 GPIO 22 -> Nano RX D0).
 * - Common GND: Pastikan GND Arduino Nano dan GND ESP32 terhubung bersama!
 *
 * Aktuator yang Dikendalikan:
 * 1. SERVO KAMERA (SG90)      : Pin D2 (Sudut: 0 - 180°, Default: 90° Netral)
 * 2. LIFTER STEPPER (NEMA 17) : Pin D10 (EN), D8 (DIR), D9 (STEP) -> DRV8825
 *    - Mode Hybrid: 180=Jog Naik, 179=Jog Turun, 91=Stop/Hold, 0..90=Mode Posisi
 * 3. SERVO GRIPPER KIRI/KANAN : Pin D3, D4 (Sudut: 0 - 180°, Default: 0° Buka)
 *
 * Format Protokol Serial:
 * "ACT:<cam>,<lift>,<grip>\n"
 * Contoh: "ACT:90,91,0\n"    -> Kamera 90°, Lift Stop/Hold, Gripper Buka 0°
 * Contoh: "ACT:90,180,0\n"   -> Kamera 90°, Lift Jog Naik terus, Gripper Buka
 * Contoh: "ACT:90,90,90\n"   -> Kamera 90°, Lift Posisi Atas, Gripper Jepit 90°
 * Mendukung juga perintah "PING\n" -> Dibalas "PONG\n"
 */

#include <Arduino.h>
#include <Servo.h>

// ======================================================================
// KONFIGURASI PIN & HARDWARE
// ======================================================================
#define SERVO_CAM_PIN 2    // Pin Servo Kamera
#define CAM_RAMP_MS 10     // Jeda (ms) tiap 1 derajat gerak servo kamera (halus & responsif)
#define SERVO_GRIP_L_PIN 3 // Pin Servo Gripper Kiri
#define SERVO_GRIP_R_PIN 4 // Pin Servo Gripper Kanan
#define SERVO_SAPU_PIN 5   // Pin Servo Penyapu
// 1 = arah kanan dibalik (180 - grip) agar menjepit simetris, 0 = searah
#define GRIP_R_INVERT 1
// Batas aman sudut fisik SG90 (toleransi 5°: 0° -> 5°, 180° -> 175°)
#define GRIP_SAFE_MIN_DEG 5
#define GRIP_SAFE_MAX_DEG 175
// Offset kalibrasi halus per sisi (derajat) jika pemasangan horn kiri/kanan sedikit beda
#define GRIP_L_OFFSET 0
#define GRIP_R_OFFSET 0
// Proteksi Anti-Stall Gripper: setelah jepit (ms), kendurkan tipis 1° sambil TETAP TAHAN (tanpa detach)
// agar capit tidak berubah bila kesenggol sekaligus tidak over-squeeze
#define GRIP_MOVE_MS 600UL       // Durasi aktif gerak gripper menuju target (ms)
#define GRIP_RELAX_DEG 1         // Kendurkan tipis (1°) setelah jepit (85/95 -> 84/96) sambil tetap tahan

// Pin Driver Stepper DRV8825 (NEMA 17)
// Pin Enable DRV8825 (Active LOW: LOW = aktif, HIGH = mati)
#define STEPPER_EN_PIN 10
// Pin Arah DRV8825 (DIR)
#define STEPPER_DIR_PIN 8
// Pin Pulsa Langkah DRV8825 (STEP)
#define STEPPER_STEP_PIN 9
// NEMA 17 full-step = 200 step/putaran (untuk mode posisi AUTO)
#define STEPPER_MAX_STEPS 200L
// Interval antar step (6000 us = halus & torsi kuat)
#define STEPPER_STEP_US 6000UL
// 1 = tahan posisi agar lift tidak melorot, 0 = matikan koil saat diam
#define STEPPER_HOLD_COIL 1

// Kode khusus mode Jog Kontinu (rentang 0..180 agar kompatibel dengan ESP32)
#define LIFT_JOG_UP_CODE 180
#define LIFT_JOG_DOWN_CODE 179
#define LIFT_JOG_STOP_CODE 91
#define JOG_TIMEOUT_MS 450UL

long targetStepperPos = 0;
long currentStepperPos = 0;
unsigned long lastStepUs = 0;
unsigned long lastJogMs = 0;
int8_t jogDir = 0; // +1 = naik terus, -1 = turun terus, 0 = mode posisi
bool coilsActive = false;

void setStepperEnable(bool enable) {
  // DRV8825 menggunakan logika Active LOW pada pin EN
  digitalWrite(STEPPER_EN_PIN, enable ? LOW : HIGH);
  coilsActive = enable;
}

// ======================================================================
// OBJEK SERVO & VARIABEL STATE
// ======================================================================
Servo servoCam;
Servo servoGripL;
Servo servoGripR;

int currentCamAngle = 90;                   // Posisi aktual servo kamera
int targetCamAngle = 90;                    // Target posisi servo kamera
int currentLiftAngle = LIFT_JOG_STOP_CODE;  // Default stop/hold di posisi awal
int currentGripAngle = 85;                  // Default posisi tertutup rapat (85 = JEPIT, 5 = BUKA)
int lastWrittenGrip = -1;                   // Cegah tulis ulang servo gripper jika tidak berubah
bool gripAttached = false;
bool gripRelaxed = false;
unsigned long lastGripMoveMs = 0;

char rxBuffer[64];
uint8_t rxIndex = 0;
unsigned long lastCmdTime = 0;
unsigned long lastCamRampMs = 0;

// ======================================================================
// FUNGSI EKSEKUSI AKTUATOR
// ======================================================================
void applyActuators(int cam, int lift, int grip) {
  // Batasi nilai rentang 0 - 180 derajat
  targetCamAngle = constrain(cam, 0, 180);
  currentLiftAngle = constrain(lift, 0, 180);
  currentGripAngle = constrain(grip, 0, 180);

  // 1. Servo Kamera digerakkan bertahap (smooth ramp) di loop()

  // 2. Eksekusi Lifter Stepper NEMA 17 + DRV8825 (Mode Hybrid)
  if (currentLiftAngle == LIFT_JOG_UP_CODE) {
    jogDir = 1;
    lastJogMs = millis();
  } else if (currentLiftAngle == LIFT_JOG_DOWN_CODE) {
    jogDir = -1;
    lastJogMs = millis();
  } else if (currentLiftAngle == LIFT_JOG_STOP_CODE) {
    jogDir = 0;
    targetStepperPos = currentStepperPos;
  } else {
    // Mode posisi standar (0 = bawah, 90 = atas dari AUTO PICKUP)
    jogDir = 0;
    targetStepperPos = map(currentLiftAngle, 0, 180, 0, STEPPER_MAX_STEPS);
  }

  // 3. Eksekusi Gripper Kiri & Kanan dengan batas aman & auto-attach saat nilai berubah
  int safeGrip = constrain(currentGripAngle, GRIP_SAFE_MIN_DEG, GRIP_SAFE_MAX_DEG);
  if (safeGrip != lastWrittenGrip) {
    lastWrittenGrip = safeGrip;
    if (!gripAttached) {
      servoGripL.attach(SERVO_GRIP_L_PIN);
      servoGripR.attach(SERVO_GRIP_R_PIN);
      gripAttached = true;
    }
    int gripL = constrain(safeGrip + GRIP_L_OFFSET, GRIP_SAFE_MIN_DEG, GRIP_SAFE_MAX_DEG);
    int baseR = GRIP_R_INVERT ? (180 - safeGrip) : safeGrip;
    int gripR = constrain(baseR + GRIP_R_OFFSET, GRIP_SAFE_MIN_DEG, GRIP_SAFE_MAX_DEG);
    servoGripL.write(gripL);
    servoGripR.write(gripR);
    lastGripMoveMs = millis();
    gripRelaxed = false;
  }
}

// ======================================================================
// PARSING PERINTAH SERIAL
// ======================================================================
void parseCommand(char *cmd) {
  // Format: "ACT:<cam>,<lift>,<grip>,<sum>" (atau legacy 3-angka valid ketat)
  if (strncmp(cmd, "ACT:", 4) == 0) {
    int cam = -1;
    int lift = -1;
    int grip = -1;
    int chk = -1;
    char extra = 0;

    int n = sscanf(cmd + 4, "%d,%d,%d,%d%c", &cam, &lift, &grip, &chk, &extra);
    bool valid = false;
    if (n == 4) {
      // Validasi checksum (cegah paket korup akibat noise UART/EMI menggerakkan servo!)
      valid = (cam >= 0 && cam <= 180 && lift >= 0 && lift <= 180 &&
               grip >= 0 && grip <= 180 && (cam + lift + grip == chk));
    } else if (n == 3) {
      // Kompatibilitas format lama: wajib 3 angka lengkap dalam rentang valid
      valid = (cam >= 0 && cam <= 180 && lift >= 0 && lift <= 180 &&
               grip >= 0 && grip <= 180);
    }

    if (valid) {
      applyActuators(cam, lift, grip);
      lastCmdTime = millis();
      Serial.println(F("ACK:OK"));
    }
  } else if (strncmp(cmd, "PING", 4) == 0) {
    Serial.println(F("PONG"));
  }
}

// ======================================================================
// SETUP
// ======================================================================
void setup() {
  // Hardware Serial ke ESP32 @ 115200 baud
  Serial.begin(115200);

  // Pasang Servo & Pin Stepper DRV8825
  servoCam.attach(SERVO_CAM_PIN);
  pinMode(STEPPER_EN_PIN, OUTPUT);
  pinMode(STEPPER_DIR_PIN, OUTPUT);
  pinMode(STEPPER_STEP_PIN, OUTPUT);
  digitalWrite(STEPPER_STEP_PIN, LOW);
  digitalWrite(STEPPER_DIR_PIN, LOW);
  setStepperEnable(STEPPER_HOLD_COIL != 0);
  servoGripL.attach(SERVO_GRIP_L_PIN);
  servoGripR.attach(SERVO_GRIP_R_PIN);
  gripAttached = true;

  // Set Posisi Default Awal
  servoCam.write(currentCamAngle);
  applyActuators(currentCamAngle, currentLiftAngle, currentGripAngle);

  Serial.println(
      F("[NANO-ACTUATOR] Siap menerima kontrol dari ESP32 Control!"));
}

// ======================================================================
// LOOP UTAMA
// ======================================================================
void loop() {
  // 1. Baca data Serial secara non-blocking
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxIndex > 0) {
        rxBuffer[rxIndex] = '\0';
        parseCommand(rxBuffer);
        rxIndex = 0;
      }
    } else if (rxIndex < sizeof(rxBuffer) - 1) {
      rxBuffer[rxIndex++] = c;
    } else {
      rxIndex = 0; // Buffer overflow, reset
    }
  }

  // 2. Smooth ramp Servo Kamera (geser 1 derajat tiap CAM_RAMP_MS agar halus)
  if (currentCamAngle != targetCamAngle) {
    unsigned long nowMs = millis();
    if (nowMs - lastCamRampMs >= CAM_RAMP_MS) {
      lastCamRampMs = nowMs;
      currentCamAngle += (currentCamAngle < targetCamAngle) ? 1 : -1;
      servoCam.write(currentCamAngle);
    }
  }

  // 2b. Proteksi Anti-Stall Servo Gripper: kendur tipis 1° setelah jepit & TETAP TAHAN (tanpa detach)
  if (gripAttached && !gripRelaxed && (millis() - lastGripMoveMs >= GRIP_MOVE_MS)) {
    gripRelaxed = true;
    if (lastWrittenGrip > 45 && GRIP_RELAX_DEG > 0) {
      int relaxVal = constrain(lastWrittenGrip - GRIP_RELAX_DEG, GRIP_SAFE_MIN_DEG, GRIP_SAFE_MAX_DEG);
      int gripL = constrain(relaxVal + GRIP_L_OFFSET, GRIP_SAFE_MIN_DEG, GRIP_SAFE_MAX_DEG);
      int baseR = GRIP_R_INVERT ? (180 - relaxVal) : relaxVal;
      int gripR = constrain(baseR + GRIP_R_OFFSET, GRIP_SAFE_MIN_DEG, GRIP_SAFE_MAX_DEG);
      servoGripL.write(gripL);
      servoGripR.write(gripR);
    }
  }

  // 3. Penggerak stepper NEMA 17 + DRV8825 (non-blocking berbasis micros())
  if (jogDir != 0 && (millis() - lastJogMs > JOG_TIMEOUT_MS)) {
    jogDir = 0;
    targetStepperPos = currentStepperPos;
  }

  bool shouldStep = false;
  bool dirUp = false;
  if (jogDir != 0) {
    shouldStep = true;
    dirUp = (jogDir > 0);
  } else if (currentStepperPos != targetStepperPos) {
    shouldStep = true;
    dirUp = (currentStepperPos < targetStepperPos);
  }

  if (shouldStep) {
    if (!coilsActive) {
      setStepperEnable(true);
    }
    unsigned long nowUs = micros();
    if (nowUs - lastStepUs >= STEPPER_STEP_US) {
      lastStepUs = nowUs;
      // Balik HIGH/LOW jika arah naik-turun terbalik
      digitalWrite(STEPPER_DIR_PIN, dirUp ? HIGH : LOW);
      delayMicroseconds(2);

      // DRV8825 butuh lebar pulsa HIGH minimal ~1.9 us
      digitalWrite(STEPPER_STEP_PIN, HIGH);
      delayMicroseconds(3);
      digitalWrite(STEPPER_STEP_PIN, LOW);

      currentStepperPos += dirUp ? 1 : -1;
      if (jogDir != 0) {
        targetStepperPos = currentStepperPos;
      }
    }
  } else if (!STEPPER_HOLD_COIL && coilsActive) {
    setStepperEnable(false);
  }
}
