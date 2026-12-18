// =========================================================================
// ControlManager.h
// =========================================================================
#pragma once

#include <Arduino.h>
#include "SystemConfig.h"
#include "CommunicationManager.h"

enum class ToolType : uint8_t {
    VACUUM_PUMP    = 0, // Bomba de vacío en pin 12 (PWM 20 kHz, 0..100%)
    SERVO_6V       = 1, // Servo MG996R en pin 13   (PWM 50 Hz, 0..180° -> 500..2500 us)
    JGY370_ENCODER = 2  // Motor DC JGY370 puente H pines 12 y 13 (PWM 20 kHz) + Encoder cuadratura
};

struct ControlInitParams {
    ToolType activeTool        = ToolType::VACUUM_PUMP;
    float    jgyKp             = 0.35f;   // Ganancia proporcional (duty % por tick)
    float    jgyKd             = 0.02f;   // Ganancia derivativa amortiguación
    float    jgyMaxDuty        = 85.0f;   // Límite de ciclo útil (%)
    int32_t  jgyDeadbandTicks  = 4;       // Banda muerta en ticks de encoder
    float    servoMinUs        = 500.0f;  // Pulso mínimo MG996R (0°)
    float    servoMaxUs        = 2500.0f; // Pulso máximo MG996R (180°)
    float    servoInitDeg      = 90.0f;   // Ángulo inicial si arranca con activeTool = SERVO_6V
    bool     invertVacuumPWM   = true;    // true = lógica invertida por optoacoplador (6N137) en pin 12
    bool     invertServoPWM    = true;    // true = lógica invertida por optoacoplador (6N137) en pin 13
};

class ControlManager {
public:
    ControlManager(SystemConfig& sysConfig, CommunicationManager& commManager, const ControlInitParams& params);

    void begin();
    void update(); // Ejecuta lazo no bloqueante de la herramienta (200 Hz) y telemetría herramienta (50 Hz)

    // =====================================================================
    // CONTROL DE MOTORES CAN (delegado sin bloqueos a CommunicationManager)
    // =====================================================================
    bool moveMotorAbs(uint8_t motorId, float angleDeg, float speedRpm, float accelDegSec2);
    bool moveMotorRel(uint8_t motorId, float deltaAngleDeg, float speedRpm, float accelDegSec2);
    bool moveMotorSpeed(uint8_t motorId, float speedRpm, float accelDegSec2);

    // Parada particular (1 motor CAN) y parada general (todos los motores CAN + herramienta)
    bool stopMotor(uint8_t motorId);
    void stopAll();

    // =====================================================================
    // CONTROL DE HERRAMIENTAS (independiente/simultáneo en pin 12 y pin 13)
    // =====================================================================
    // Cambia la herramienta activa para el comando genérico TOOL:<val>.
    // Entre VACUUM_PUMP y SERVO_6V no apaga ni interrumpe la otra herramienta.
    void setActiveTool(ToolType newTool);

    // Comando genérico sobre activeTool:
    // - VACUUM_PUMP:    value = 0.0 .. 100.0 (% succión en pin 12)
    // - SERVO_6V:       value = 0.0 .. 180.0 (grados MG996R en pin 13)
    // - JGY370_ENCODER: value = posición objetivo en ticks del encoder de cuadratura
    void setToolCommand(float value);

    // Control directo simultáneo (operativos en modo VACUUM_PUMP y SERVO_6V)
    void setVacuumPump(float percent);
    void setServoAngle(float angleDeg);
    void disableServo();

    // Cambia inversión por software en caliente y reaplica las salidas actuales
    void setToolPWMInversion(bool invertVac, bool invertServo);
    void printToolInfo();

    // Control directo en lazo abierto para JGY370 (-100.0 .. +100.0 %)
    void setJGY370OpenLoopSpeed(float dutySignedPercent);
    void stopTool();
    void zeroToolEncoder();

    // Procesa órdenes de herramienta enviadas desde ROS vía CommunicationManager
    void handleExternalCommand(const char* cmdLine);

    ToolType getActiveTool() const { return _params.activeTool; }

private:
    void applyVacuumPump(float percent);
    void applyServo6V(float angleDeg);
    void updateJGY370ClosedLoop();

    SystemConfig&         _sysConfig;
    CommunicationManager& _commManager;
    ControlInitParams     _params;

    float    _toolTargetValue;
    float    _vacuumDutyPercent;
    float    _servoAngleDeg;
    bool     _servoEnabled;
    bool     _hwInHBridgeMode;
    bool     _jgyClosedLoopActive;
    int32_t  _prevEncTicks;
    uint32_t _lastControlMicros;
    uint32_t _lastToolTelemMillis;
};
