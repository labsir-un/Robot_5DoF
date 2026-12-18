// =========================================================================
// CommunicationManager.h
// =========================================================================
#pragma once

#include <Arduino.h>
#include <Preferences.h>
#include "SystemConfig.h"

#define NUM_MOTORS_CAN            5
#define MKS_ENCODER_RES           16384.0
#define MKS_ENCODER_COUNTS_INT    16384
#define MKS_MAX_AXIS_COUNTS       8388607LL
#define MKS_MICROSTEPS            64
#define GEAR_RATIO_DEFAULT        30.0f
#define GEAR_RATIO_SHOULDER       60.0f

// Valores oficiales comando CAN 0x82 (Set work mode)
#define MKS_MODE_CR_OPEN          0x00
#define MKS_MODE_CR_CLOSE         0x01
#define MKS_MODE_CR_VFOC          0x02
#define MKS_MODE_SR_OPEN          0x03
#define MKS_MODE_SR_CLOSE         0x04
#define MKS_MODE_SR_VFOC          0x05

// Valores oficiales comando CAN 0x86 (Set motor rotation direction)
#define MKS_DIR_CW                0x00
#define MKS_DIR_CCW               0x01

// Parámetros de persistencia rápida en NVS y auto-alineación al arranque
#define NVS_NAMESPACE                  "mks_calib"
#define NVS_SETTLE_TIME_MS             100U    // Espera tras frenar para guardar en NVS (ms)
#define NVS_MIN_SAVE_DELTA_DEG         0.12f   // Cambio mínimo (°) para escribir en NVS
#define NVS_EMERGENCY_ERR_DEG          1.40f   // Error angular motor (°) para guardado preventivo pre-stall
#define BOOT_ALIGN_SPEED_DEG_S         10.0f   // Velocidad suave (°/s salida) al recuperar posición al encender
#define BOOT_ALIGN_DEADBAND_DEG        0.25f   // Banda muerta (° salida) al arrancar para absorber rizado de imán torcido

// Velocidades y aceleraciones suaves por defecto para poses de Homing
#define HOME_DEFAULT_SPEED_RPM         1.5f    // Velocidad por defecto para HOME y HOMEZERO (RPM salida = 9 °/s)
#define HOME_DEFAULT_ACCEL_DEG_S2      5.0f    // Aceleración por defecto para HOME y HOMEZERO (°/s² salida)
#define HOME_REST_DEFAULT_SPEED_RPM    0.5f    // Velocidad por defecto para HOME_REST / HOMEREPOSO (RPM salida = 3 °/s)
#define HOME_REST_DEFAULT_ACCEL_DEG_S2 3.0f    // Aceleración por defecto para HOME_REST / HOMEREPOSO (°/s² salida)

struct MKSFOCProfile {
    uint8_t  workMode;       // 0x04 = SR_CLOSE, 0x05 = SR_vFOC
    uint16_t currentMa;      // Corriente máxima de trabajo (mA)
    uint8_t  microsteps;     // 16, 32, 64 o 128
};

struct MKSMotorState {
    uint8_t  motorId;            // ID CAN (ej. 0x01..0x05)
    bool     online;             // Responde en bus CAN
    bool     enabled;            // Estado pin/driver habilitado (0x3A / 0xF3)
    bool     stalled;            // Protección rotor bloqueado activa (0x3E)
    uint8_t  motionStatus;       // Estado movimiento MKS (0xF1 / 0xF4 / 0xF5)
    float    angleDeg;           // Ángulo absoluto calibrado + offset eje de salida (°)
    float    speedRpm;           // Velocidad eje de salida (RPM)
    float    angleErrorDeg;      // Error angular eje motor (°)
    float    estimatedCurrentMa; // Corriente estimada FOC (mA)
    int32_t  pulses;             // Pasos/pulsos recibidos (0x33)
    int64_t  encoderTicks;       // Cuentas calibradas equivalentes encoder 14-bit
    uint32_t lastRxMillis;
};

// Callback para comandos externos no-CAN (ej. herramienta o stop general desde Serial ROS)
typedef void (*ExternalCommandCallback)(const char* cmdLine);

class CommunicationManager {
public:
    explicit CommunicationManager(SystemConfig& sysConfig);

    void begin();
    void update(); // Llamar en cada ciclo de loop(): RX CAN, polling round-robin, NVS, RX/TX Serial ROS

    void setCommandCallback(ExternalCommandCallback cb) { _commandCallback = cb; }
    void setGearRatio(uint8_t motorId, float ratio);
    void setAutoAlignOnBoot(bool enable);

    // Modo de trabajo MKS por CAN (0x82: 0x04 = SR_CLOSE, 0x05 = SR_vFOC)
    bool setMotorWorkMode(uint8_t motorId, uint8_t workMode, bool persistNvs = true);
    uint8_t getMotorWorkMode(uint8_t motorId) const;

    // Dirección de giro por motor (sincroniza CAN 0x86 e invierte sentido angular en tramas CAN)
    bool setMotorDirectionCAN(uint8_t motorId, uint8_t dirMode);
    uint8_t getMotorDirectionCAN(uint8_t motorId) const;

    // Límites articulares de giro en grados de salida [minDeg, maxDeg] con bloqueo estricto
    bool setJointLimits(uint8_t motorId, float minDeg, float maxDeg, bool persistNvs = true);
    float getMinAngleLimit(uint8_t motorId) const;
    float getMaxAngleLimit(uint8_t motorId) const;

    // Velocidad (RPM salida) y aceleración (°/s² salida) por defecto
    void setDefaultSpeed(uint8_t motorId, float speedRpm, bool persistNvs = true);
    void setDefaultSpeedAll(float speedRpm, bool persistNvs = true);
    float getDefaultSpeed(uint8_t motorId) const;

    void setDefaultAcceleration(uint8_t motorId, float accelDegSec2, bool persistNvs = true);
    void setDefaultAccelerationAll(float accelDegSec2, bool persistNvs = true);
    float getDefaultAcceleration(uint8_t motorId) const;

    // Vector de offsets angulares por eje (° en articulación de salida)
    void setAngleOffset(uint8_t motorId, float offsetDeg, bool persistNvs = true);
    void setAngleOffsets(const float* offsetsDeg, uint8_t count, bool persistNvs = true);
    float getAngleOffset(uint8_t motorId) const;

    // =====================================================================
    // POSICIONES DE HOME (HOMEZERO, HOME, HOME_REST / HOMEREPOSO)
    // =====================================================================
    bool goHomeZero(float speedRpm = -1.0f, float accelDegSec2 = -1.0f);
    bool goHome(float speedRpm = -1.0f, float accelDegSec2 = -1.0f);
    bool goHomeRest(float speedRpm = -1.0f, float accelDegSec2 = -1.0f);

    bool setHomePose(const float* anglesDeg, uint8_t count, bool persistNvs = true);
    bool setCurrentPoseAsHome(bool persistNvs = true);

    bool setHomeRestPose(const float* anglesDeg, uint8_t count, bool persistNvs = true);
    bool setCurrentPoseAsHomeRest(bool persistNvs = true);

    // =====================================================================
    // ÓRDENES CAN AL MKS (usando ID de motor CAN, ej: 1..5 o 0x01..0x05)
    // =====================================================================
    bool sendFrameMKS(uint8_t motorId, uint8_t cmdCode, const uint8_t* payload, uint8_t payloadLen);

    bool setZeroHome(uint8_t motorId);
    bool setZeroHomeAll();
    bool calibrateMotorAtKnownAngle(uint8_t motorId, float knownAngleDeg);
    bool calibrateAtKnownPose(const float* knownAnglesDeg, uint8_t count);
    void saveAllAnglesToNVS();

    // Movimiento absoluto y relativo (bloquea estrictamente si excede límites o geometría)
    bool applyRelAngle(uint8_t motorId, float deltaAngleDeg);
    bool applyRelAngle(uint8_t motorId, float deltaAngleDeg, float speedRpm, float accelDegSec2);

    bool applyAbsAngle(uint8_t motorId, float targetAngleDeg);
    bool applyAbsAngle(uint8_t motorId, float targetAngleDeg, float speedRpm, float accelDegSec2);

    // Movimiento por velocidad: (idMotor, velocidad[RPM salida], aceleracion[°/s²])
    bool applySpeed(uint8_t motorId, float speedRpm);
    bool applySpeed(uint8_t motorId, float speedRpm, float accelDegSec2);

    // Parada particular y parada general
    bool applyStop(uint8_t motorId);
    bool applyStopAll();

    bool setMotorEnable(uint8_t motorId, bool enable);
    bool releaseStallProtection(uint8_t motorId, bool setZeroAfter = false);
    bool setMotorCurrentMA(uint8_t motorId, uint16_t currentMa, bool persistNvs = false);
    bool setMotorMicrosteps(uint8_t motorId, uint8_t microsteps);
    bool applyFOCProfile(uint8_t motorId);

    // =====================================================================
    // CONSULTAS CAN AL MKS (no bloqueantes; actualizan MKSMotorState al llegar RX)
    // =====================================================================
    bool requestSingleTurnAngle(uint8_t motorId); // 0x30 -> ángulo magnético univuelta (0..16383)
    bool requestAngleError(uint8_t motorId);      // 0x39 -> error angular y corriente estimada FOC
    bool requestEnableStatus(uint8_t motorId);    // 0x3A -> estado habilitado
    bool requestStallStatus(uint8_t motorId);     // 0x3E -> estado protección bloqueo
    bool requestMotorStatus(uint8_t motorId);     // 0xF1 -> estado de ejecución del movimiento
    bool requestSpeed(uint8_t motorId);           // 0x32 -> velocidad real RPM
    bool requestAngleAbsolute(uint8_t motorId);   // 0x31 -> posición encoder int48_t
    bool requestPulses(uint8_t motorId);          // 0x33 -> pasos/pulsos acumulados int32_t

    // Acceso a telemetría decodificada
    const MKSMotorState& getMotorState(uint8_t motorId) const;
    void publishToolTelemetry(uint8_t toolType, int32_t encoderTicks, float currentCommand);

private:
    int8_t findMotorIndexById(uint8_t motorId) const;
    bool validateChecksumMKS(const twai_message_t& frame) const;

    // Validación estricta de límites individuales y combinaciones geométricas acopladas
    bool isWithinJointLimits(uint8_t idx, float angleDeg, bool logError = true) const;
    bool validateCoupledGeometry(const float* targetPose, bool logError = true) const;
    bool validatePoseStrict(const float* targetPose, uint8_t count, bool logError = true) const;
    bool validateSingleAxisMoveStrict(uint8_t idx, float targetAngleDeg, bool logError = true) const;

    uint8_t accelDegSec2ToMKSByte(uint8_t idx, float accelDegSec2) const;
    int32_t outputDegToMotorCounts24(uint8_t idx, float degOutput) const;
    int64_t outputDegToCounts64(uint8_t idx, float degOutput) const;
    float countsToOutputDeg(uint8_t idx, int64_t counts) const;
    uint16_t outputRpmToMotorRpm(uint8_t idx, float rpmOutput, uint16_t minRpm) const;
    bool moveAllToPose(const float* targetPose, float speedRpm, float accelDegSec2);

    // Gestión de NVS, vector de offsets y reconstrucción univuelta 0x30
    void loadCalibrationFromNVS();
    void persistMotorCalibrationNVS(uint8_t idx);
    void persistMotorOffsetNVS(uint8_t idx);
    void persistMotorAngleNVS(uint8_t idx);
    void persistMotorMotionDefaultsNVS(uint8_t idx);
    void persistMotorCurrentNVS(uint8_t idx);
    void persistMotorWorkModeNVS(uint8_t idx);
    void persistMotorLimitsNVS(uint8_t idx);
    void persistHomePosesNVS();
    void finalizePoseCalibration(uint8_t idx);
    void tryRecoverZeroFromSingleTurn(uint8_t idx);
    void updateNVSSaveLogic();
    void printNVSInfo();
    void printMotionInfo();
    void printHardwareInfo();
    void printLimitsInfo();
    void printHomeInfo();

    void pollNextMotorCAN();
    void processIncomingCAN();
    void processSerialROS();
    void handleSerialLine(char* line);
    void sendTelemetryToROS();

    SystemConfig& _sysConfig;
    Preferences   _prefs;

    uint8_t _activeMotorCount;
    MKSFOCProfile _focProfiles[NUM_MOTORS_CAN];
    MKSMotorState _states[NUM_MOTORS_CAN];

    int64_t  _lastEncoderPos[NUM_MOTORS_CAN];
    uint32_t _lastReadMicros[NUM_MOTORS_CAN];
    bool     _firstReadReady[NUM_MOTORS_CAN];
    float    _gearRatios[NUM_MOTORS_CAN];
    uint8_t  _canDirMode[NUM_MOTORS_CAN];   // 0x00 = CW, 0x01 = CCW (enviado por CAN 0x86)
    int8_t   _dirSign[NUM_MOTORS_CAN];      // +1 = sentido directo, -1 = sentido invertido en tramas CAN
    bool     _canDirSynced[NUM_MOTORS_CAN]; // Confirma envío de 0x82 y 0x86 cuando el driver está online

    // Límites articulares en grados de salida
    float    _minAngleDeg[NUM_MOTORS_CAN];
    float    _maxAngleDeg[NUM_MOTORS_CAN];
    float    _cmdTargetDeg[NUM_MOTORS_CAN]; // Último objetivo válido comandado por eje
    bool     _velModeActive[NUM_MOTORS_CAN];
    int8_t   _velModeSign[NUM_MOTORS_CAN];

    float    _defaultSpeedRpm[NUM_MOTORS_CAN];
    float    _defaultAccelDegSec2[NUM_MOTORS_CAN];
    bool     _setZeroOnUnlock[NUM_MOTORS_CAN];

    // Posiciones de Home predefinidas
    float    _poseHomeZero[NUM_MOTORS_CAN];
    float    _poseHomeWork[NUM_MOTORS_CAN];
    float    _poseHomeRest[NUM_MOTORS_CAN];
    bool     _homeRestDefined;

    // Vector de offsets por articulación y calibración univuelta 0x30 + NVS
    float    _angleOffsetsDeg[NUM_MOTORS_CAN];
    bool     _magZeroValid[NUM_MOTORS_CAN];
    uint16_t _magZeroRaw[NUM_MOTORS_CAN];
    float    _savedAngleDeg[NUM_MOTORS_CAN];
    int64_t  _offsetCounts[NUM_MOTORS_CAN];

    bool     _hasSingleTurn[NUM_MOTORS_CAN];
    uint16_t _lastSingleTurnRaw[NUM_MOTORS_CAN];
    bool     _hasMultiTurn[NUM_MOTORS_CAN];
    int64_t  _lastMultiTurnRaw[NUM_MOTORS_CAN];

    bool     _pendingZeroCalib[NUM_MOTORS_CAN];
    bool     _pendingPoseCalib[NUM_MOTORS_CAN];
    float    _pendingKnownAngleDeg[NUM_MOTORS_CAN];
    bool     _bootRecovered[NUM_MOTORS_CAN];
    bool     _bootAligned[NUM_MOTORS_CAN];
    bool     _autoAlignOnBoot;

    // Detección rápida de fin de movimiento y estabilización para NVS
    bool     _axisDirty[NUM_MOTORS_CAN];
    bool     _axisMoving[NUM_MOTORS_CAN];
    uint32_t _stillSinceMillis[NUM_MOTORS_CAN];

    float    _lastRosTarget[NUM_MOTORS_CAN];
    bool     _hasRosTarget[NUM_MOTORS_CAN];

    uint32_t _telemetryTimerMicros;
    uint32_t _rosPublishTimerMillis;
    uint8_t  _pollMotorIdx;
    uint8_t  _pollQueryStep;

    char     _serialBuffer[512];
    uint16_t _serialIdx;

    ExternalCommandCallback _commandCallback;
};