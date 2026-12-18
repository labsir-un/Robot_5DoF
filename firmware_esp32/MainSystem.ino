// =========================================================================
// MainSystem.ino
// =========================================================================
#include <Arduino.h>
#include "SystemConfig.h"
#include "CommunicationManager.h"
#include "ControlManager.h"

// =========================================================================
// ASIGNACIÓN DE PINES
// =========================================================================
#if defined(CONFIG_IDF_TARGET_ESP32S3) 
  // Freenove ESP32-S3 (evita pines Flash/PSRAM 26-37, USB 19-20 y strapping 0,3,45,46)
  byte canPins[2]      = { 17, 18 }; // {CAN_TX, CAN_RX}
  byte pwmLeftPins[1]  = { 12 };     // Pin 12: Bomba de vacío (20 kHz) / Puente H IN1
  byte pwmRightPins[1] = { 13 };     // Pin 13: Servo MG996R (50 Hz) / Puente H IN2
  byte qEncAPins[1]    = { 6 };      // Encoder cuadratura canal A
  byte qEncBPins[1]    = { 7 };      // Encoder cuadratura canal B
#else
  // ESP32 clásico / WROOM-32 (nota: GPIO 12 es pin strapping MTDI en WROOM-32;
  // si hay pull-up externo fuerte a 3.3V en pin 12 puede impedir el arranque en ESP32 clásico)
  byte canPins[2]      = { 17, 18 }; // {CAN_TX, CAN_RX}
  byte pwmLeftPins[1]  = { 23 };     // Pin 12: Bomba de vacío (20 kHz) / Puente H IN1
  byte pwmRightPins[1] = { 22 };     // Pin 13: Servo MG996R (50 Hz) / Puente H IN2
  byte qEncAPins[1]    = { 32 };     // Encoder cuadratura canal A
  byte qEncBPins[1]    = { 33 };     // Encoder cuadratura canal B
#endif

// IDs CAN activos (cambia a 5 elementos y dimCanIds=5 cuando conectes M5)
uint32_t canIds[4] = { 0x01, 0x02, 0x03, 0x04 };

SystemConfig sysConfig(
    nullptr,      // i2cPins
    canPins,      // CANPins
    4,            // dimCanIds (4 motores activos; pon 5 cuando conectes M5)
    canIds,       // canIds
    qEncAPins,    // pQEncA
    qEncBPins,    // pQEncB
    pwmLeftPins,  // pPWMLeft  -> Pin 12 (Bomba de vacío)
    pwmRightPins, // pPWMRight -> Pin 13 (Servo MG996R)
    0, nullptr,   // AnalogIn
    0, nullptr,   // DigIn
    0, nullptr    // DigOut
);

CommunicationManager commManager(sysConfig);

// Configuración de herramientas:
// - activeTool define a qué responde el comando genérico TOOL:<val>.
// - VAC:<0..100> y SERVO:<0..180> funcionan en simultáneo sin cambiar activeTool.
// - invertVacuumPWM / invertServoPWM en true compensan el optoacoplador inversor (6N137).
ControlInitParams controlParams = {
    .activeTool       = ToolType::VACUUM_PUMP,
    .jgyKp            = 0.35f,
    .jgyKd            = 0.02f,
    .jgyMaxDuty       = 85.0f,
    .jgyDeadbandTicks = 4,
    .servoMinUs       = 500.0f,
    .servoMaxUs       = 2500.0f,
    .servoInitDeg     = 90.0f,
    .invertVacuumPWM  = true,
    .invertServoPWM   = true
};

ControlManager controlManager(sysConfig, commManager, controlParams);

void setup() {
    // Configurar inversión ANTES de start() para garantizar estado seguro OFF en pines 12 y 13
    sysConfig.setToolPWMInversion(controlParams.invertVacuumPWM, controlParams.invertServoPWM);
    sysConfig.start();
    commManager.begin();
    controlManager.begin();
}

void loop() {
    commManager.update();
    controlManager.update();
}
