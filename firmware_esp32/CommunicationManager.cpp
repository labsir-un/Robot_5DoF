// =========================================================================
// CommunicationManager.cpp
// =========================================================================
#include "CommunicationManager.h"
#include <math.h>
#include <string.h>
#include <strings.h>
#include <stdlib.h>

// =========================================================================
// VECTOR DE DIRECCIÓN DE GIRO POR MOTOR
//   MKS_DIR_CW  (0x00) = Giro directo (+1)
//   MKS_DIR_CCW (0x01) = Giro invertido (-1 en tramas CAN + comando 0x86)
// =========================================================================
static const uint8_t DIRECCION_CAN_MOTORES[NUM_MOTORS_CAN] = {
    MKS_DIR_CW,   // M1 (Base): directo
    MKS_DIR_CW,   // M2 (Hombro): directo
    MKS_DIR_CCW,  // M3 (Codo): invertido
    MKS_DIR_CW,   // M4 (Muñeca Pitch): directo
    MKS_DIR_CW    // M5 (Muñeca Roll): directo
};

// =========================================================================
// LÍMITES ARTICULARES POR DEFECTO (° EN EJE DE SALIDA)
// =========================================================================
static const float DEFAULT_MIN_ANGLE_DEG[NUM_MOTORS_CAN] = {
    -150.0f, // M1: -150° a 150°
     -60.0f, // M2: -60° a 135°
    -150.0f, // M3: -150° a 140°
    -120.0f, // M4: -120° a 120°
    -180.0f  // M5: -180° a 180°
};

static const float DEFAULT_MAX_ANGLE_DEG[NUM_MOTORS_CAN] = {
     150.0f, // M1: -150° a 150°
     135.0f, // M2: -60° a 135°
     140.0f, // M3: -150° a 140°
     120.0f, // M4: -120° a 120°
     180.0f  // M5: -180° a 180°
};

static const char* workModeToStr(uint8_t mode) {
    switch (mode) {
        case MKS_MODE_CR_OPEN:  return "CR_OPEN";
        case MKS_MODE_CR_CLOSE: return "CR_CLOSE";
        case MKS_MODE_CR_VFOC:  return "CR_vFOC";
        case MKS_MODE_SR_OPEN:  return "SR_OPEN";
        case MKS_MODE_SR_CLOSE: return "SR_CLOSE";
        case MKS_MODE_SR_VFOC:  return "SR_vFOC";
        default:                return "UNKNOWN";
    }
}

// Extrae números flotantes separados por comas, espacios o tabulaciones
static uint8_t parseFloatArgs(const char* str, float* outVals, uint8_t maxVals) {
    if (str == nullptr || outVals == nullptr || maxVals == 0) return 0;
    uint8_t count = 0;
    const char* p = str;
    while (*p != '\0' && count < maxVals) {
        while (*p == ' ' || *p == '\t' || *p == ',' || *p == ';') {
            p++;
        }
        if (*p == '\0') break;
        char* endPtr = nullptr;
        float val = strtof(p, &endPtr);
        if (endPtr == p) break;
        outVals[count++] = val;
        p = endPtr;
    }
    return count;
}

// Coincidencia exacta de comando con delimitador opcional (':' o espacio) sin colisiones de prefijo
static bool matchCmdPrefix(const char* line, const char* prefix, const char** outArgs = nullptr) {
    size_t len = strlen(prefix);
    if (strncasecmp(line, prefix, len) != 0) return false;
    char next = line[len];
    if (next != '\0' && next != ':' && next != ' ' && next != '\t') return false;
    if (outArgs != nullptr) {
        const char* p = line + len;
        while (*p == ':' || *p == ' ' || *p == '\t') p++;
        *outArgs = p;
    }
    return true;
}

CommunicationManager::CommunicationManager(SystemConfig& sysConfig)
    : _sysConfig(sysConfig),
      _activeMotorCount(NUM_MOTORS_CAN),
      _homeRestDefined(true),
      _autoAlignOnBoot(true),
      _telemetryTimerMicros(0),
      _rosPublishTimerMillis(0),
      _pollMotorIdx(0),
      _pollQueryStep(0),
      _serialIdx(0),
      _commandCallback(nullptr) {

    const float defaultRatios[NUM_MOTORS_CAN] = {
        GEAR_RATIO_DEFAULT,   // M1 (Base): 30:1
        GEAR_RATIO_SHOULDER,  // M2 (Hombro): 60:1
        GEAR_RATIO_DEFAULT,   // M3 (Codo): 30:1
        GEAR_RATIO_DEFAULT,   // M4 (Muñeca Pitch): 30:1
        GEAR_RATIO_DEFAULT    // M5 (Muñeca Roll): 30:1
    };

    // Velocidad por defecto en RPM del eje de salida (4 RPM @ 30:1 = 24 °/s; 3 RPM @ 60:1 = 18 °/s)
    const float defaultSpeeds[NUM_MOTORS_CAN] = {
        4.0f,  // M1
        3.0f,  // M2
        4.0f,  // M3
        4.0f,  // M4
        4.0f   // M5
    };

    // Vector inicial de offsets angulares por eje (° en salida)
    const float defaultOffsets[NUM_MOTORS_CAN] = {
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f
    };

    // Posiciones de Home por defecto (° en salida, dentro de los límites articulares)
    const float initHomeZero[NUM_MOTORS_CAN] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    const float initHomeWork[NUM_MOTORS_CAN] = { 90.0f, 60.0f, -60.0f, 60.0f, 0.0f };
    const float initHomeRest[NUM_MOTORS_CAN] = { -90.0f, 0.0f, -57.0f, 57.0f, 0.0f };

    // Perfiles iniciales: M1 en SR_CLOSE (4) y M2..M5 en SR_vFOC (5)
    _focProfiles[0] = {MKS_MODE_SR_CLOSE, 2000, MKS_MICROSTEPS};
    _focProfiles[1] = {MKS_MODE_SR_VFOC,  2200, MKS_MICROSTEPS};
    _focProfiles[2] = {MKS_MODE_SR_VFOC,  2000, MKS_MICROSTEPS};
    _focProfiles[3] = {MKS_MODE_SR_VFOC,  2000, MKS_MICROSTEPS};
    _focProfiles[4] = {MKS_MODE_SR_VFOC,  2000, MKS_MICROSTEPS};

    for (uint8_t i = 0; i < NUM_MOTORS_CAN; i++) {
        _lastEncoderPos[i] = 0;
        _lastReadMicros[i] = 0;
        _firstReadReady[i] = false;
        _gearRatios[i] = defaultRatios[i];

        bool inverted = (DIRECCION_CAN_MOTORES[i] == MKS_DIR_CCW);
        _canDirMode[i]   = inverted ? MKS_DIR_CCW : MKS_DIR_CW;
        _dirSign[i]      = inverted ? -1 : 1;
        _canDirSynced[i] = false;

        _minAngleDeg[i]   = DEFAULT_MIN_ANGLE_DEG[i];
        _maxAngleDeg[i]   = DEFAULT_MAX_ANGLE_DEG[i];
        _cmdTargetDeg[i]  = 0.0f;
        _velModeActive[i] = false;
        _velModeSign[i]   = 1;

        _defaultSpeedRpm[i] = defaultSpeeds[i];
        _defaultAccelDegSec2[i] = 12.0f;
        _setZeroOnUnlock[i] = false;

        _poseHomeZero[i] = initHomeZero[i];
        _poseHomeWork[i] = initHomeWork[i];
        _poseHomeRest[i] = initHomeRest[i];

        _angleOffsetsDeg[i] = defaultOffsets[i];
        _magZeroValid[i] = false;
        _magZeroRaw[i] = 0;
        _savedAngleDeg[i] = defaultOffsets[i];
        _offsetCounts[i] = 0;

        _hasSingleTurn[i] = false;
        _lastSingleTurnRaw[i] = 0;
        _hasMultiTurn[i] = false;
        _lastMultiTurnRaw[i] = 0;

        _pendingZeroCalib[i] = false;
        _pendingPoseCalib[i] = false;
        _pendingKnownAngleDeg[i] = 0.0f;
        _bootRecovered[i] = false;
        _bootAligned[i] = false;

        _axisDirty[i] = false;
        _axisMoving[i] = false;
        _stillSinceMillis[i] = 0;

        _lastRosTarget[i] = 0.0f;
        _hasRosTarget[i] = false;

        _states[i] = {};
        _states[i].motorId = (uint8_t)(i + 1);
    }
}

void CommunicationManager::begin() {
    uint8_t cfgCount = _sysConfig.getNumCanIds();
    if (cfgCount > 0 && cfgCount <= NUM_MOTORS_CAN) {
        _activeMotorCount = cfgCount;
    }

    // Cargar calibración NVS, modos, corrientes, límites, defaults y poses de Home
    loadCalibrationFromNVS();

    for (uint8_t i = 0; i < _activeMotorCount; i++) {
        uint32_t id = _sysConfig.getCanId(i);
        _states[i].motorId = (id > 0) ? (uint8_t)(id & 0xFF) : (uint8_t)(i + 1);

        if (_magZeroValid[i]) {
            _states[i].angleDeg = _savedAngleDeg[i];
        } else {
            _states[i].angleDeg = _angleOffsetsDeg[i];
        }
        _cmdTargetDeg[i] = _states[i].angleDeg;

        // Envía modo de trabajo (0x82), dirección de giro (0x86), corriente (0x83) y habilita
        setMotorWorkMode(_states[i].motorId, _focProfiles[i].workMode, false);
        delay(5);
        setMotorDirectionCAN(_states[i].motorId, _canDirMode[i]);
        _canDirSynced[i] = false; // Reconfirmará 0x82 y 0x86 al recibir la primera respuesta online
        delay(5);
        setMotorCurrentMA(_states[i].motorId, _focProfiles[i].currentMa, false);
        setMotorEnable(_states[i].motorId, true);
        requestSingleTurnAngle(_states[i].motorId);
        requestAngleAbsolute(_states[i].motorId);
        requestStallStatus(_states[i].motorId);
    }

    // Ventana breve no bloqueante (hasta 120 ms) para recibir 0x30 y 0x31 iniciales
    uint32_t bootWaitStart = millis();
    while (millis() - bootWaitStart < 120) {
        processIncomingCAN();
        bool allReady = true;
        for (uint8_t i = 0; i < _activeMotorCount; i++) {
            if (!_bootRecovered[i]) {
                allReady = false;
            }
        }
        if (allReady) break;
        delay(2);
    }

    _telemetryTimerMicros = micros();
    _rosPublishTimerMillis = millis();
}

void CommunicationManager::update() {
    // 1. Recuperación automática de bus CAN si hubo fallo físico
    _sysConfig.maintainCANBus();

    // 2. Drenado inmediato de todas las tramas RX pendientes del bus CAN
    processIncomingCAN();

    // 3. Supervisión de timeout de enlace por motor (1000 ms) y resincronización 0x82 / 0x86
    uint32_t nowMillis = millis();
    for (uint8_t i = 0; i < _activeMotorCount; i++) {
        bool isOnline = (_states[i].lastRxMillis > 0) &&
                        ((nowMillis - _states[i].lastRxMillis) <= 1000);
        _states[i].online = isOnline;

        if (!isOnline) {
            _canDirSynced[i] = false;
        } else if (!_canDirSynced[i]) {
            bool okMode = setMotorWorkMode(_states[i].motorId, _focProfiles[i].workMode, false);
            bool okDir  = setMotorDirectionCAN(_states[i].motorId, _canDirMode[i]);
            if (okMode && okDir) {
                _canDirSynced[i] = true;
            }
        }
    }

    // 4. Muestreo Round-Robin no bloqueante (1 trama cada 2.5 ms = 400 Hz global)
    uint32_t nowMicros = micros();
    if (nowMicros - _telemetryTimerMicros >= 2500) {
        _telemetryTimerMicros = nowMicros;
        pollNextMotorCAN();
    }

    // 5. Evaluación rápida de fin de movimiento y estabilización para guardar en NVS
    updateNVSSaveLogic();

    // 6. Lectura no bloqueante de órdenes desde ROS 2 / Serial
    processSerialROS();

    // 7. Publicación periódica de estado completo hacia ROS 2 a 50 Hz (cada 20 ms)
    if (nowMillis - _rosPublishTimerMillis >= 20) {
        _rosPublishTimerMillis = nowMillis;
        sendTelemetryToROS();
    }
}

int8_t CommunicationManager::findMotorIndexById(uint8_t motorId) const {
    for (uint8_t i = 0; i < _activeMotorCount; i++) {
        if (_states[i].motorId == motorId) return (int8_t)i;
    }
    return -1;
}

// =========================================================================
// VALIDACIÓN ESTRICTA DE LÍMITES Y GEOMETRÍA ACOPLADA (ANTI-COLISIÓN)
// =========================================================================
bool CommunicationManager::isWithinJointLimits(uint8_t idx, float angleDeg, bool logError) const {
    if (idx >= NUM_MOTORS_CAN || !isfinite(angleDeg)) return false;

    const float eps = 0.05f;
    if (angleDeg < (_minAngleDeg[idx] - eps) || angleDeg > (_maxAngleDeg[idx] + eps)) {
        if (logError) {
            Serial.printf("ERR:LIMIT_EXCEEDED,id=%u,req=%.2f,min=%.2f,max=%.2f\n",
                          _states[idx].motorId, angleDeg, _minAngleDeg[idx], _maxAngleDeg[idx]);
        }
        return false;
    }
    return true;
}

bool CommunicationManager::validateCoupledGeometry(const float* targetPose, bool logError) const {
    if (targetPose == nullptr) return false;

    float q1 = targetPose[0];
    float q2 = targetPose[1];
    float q3 = targetPose[2];
    float q4 = targetPose[3];
    (void)q1;

    // 1) Plegado cerrado Hombro (M2) + Codo (M3)
    if (q2 < -35.0f && q3 < -115.0f) {
        if (logError) {
            Serial.printf("ERR:COLLISION_RISK,elbow_fold,q2=%.2f,q3=%.2f\n", q2, q3);
        }
        return false;
    }

    // 2) Plegado extremo Codo (M3) + Muñeca Pitch (M4)
    if (fabsf(q3) > 130.0f && fabsf(q4) > 105.0f) {
        if (logError) {
            Serial.printf("ERR:COLLISION_RISK,wrist_fold,q3=%.2f,q4=%.2f\n", q3, q4);
        }
        return false;
    }

    return true;
}

bool CommunicationManager::validatePoseStrict(const float* targetPose, uint8_t count, bool logError) const {
    if (targetPose == nullptr || count < _activeMotorCount) return false;

    float fullPose[NUM_MOTORS_CAN];
    for (uint8_t i = 0; i < NUM_MOTORS_CAN; i++) {
        if (i < count) {
            if (!isWithinJointLimits(i, targetPose[i], logError)) {
                return false;
            }
            fullPose[i] = targetPose[i];
        } else {
            fullPose[i] = _cmdTargetDeg[i];
        }
    }

    return validateCoupledGeometry(fullPose, logError);
}

bool CommunicationManager::validateSingleAxisMoveStrict(uint8_t idx, float targetAngleDeg, bool logError) const {
    if (idx >= _activeMotorCount) return false;

    if (!isWithinJointLimits(idx, targetAngleDeg, logError)) {
        return false;
    }

    float projectedPose[NUM_MOTORS_CAN];
    for (uint8_t i = 0; i < NUM_MOTORS_CAN; i++) {
        projectedPose[i] = (i == idx) ? targetAngleDeg : _cmdTargetDeg[i];
    }

    return validateCoupledGeometry(projectedPose, logError);
}

void CommunicationManager::setGearRatio(uint8_t motorId, float ratio) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx >= 0 && ratio > 0.0f) _gearRatios[idx] = ratio;
}

bool CommunicationManager::setMotorWorkMode(uint8_t motorId, uint8_t workMode, bool persistNvs) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx < 0 || workMode > MKS_MODE_SR_VFOC) return false;

    _focProfiles[idx].workMode = workMode;
    if (persistNvs) {
        persistMotorWorkModeNVS((uint8_t)idx);
    }
    return sendFrameMKS(motorId, 0x82, &_focProfiles[idx].workMode, 1);
}

uint8_t CommunicationManager::getMotorWorkMode(uint8_t motorId) const {
    int8_t idx = findMotorIndexById(motorId);
    return (idx >= 0) ? _focProfiles[idx].workMode : MKS_MODE_SR_VFOC;
}

bool CommunicationManager::setMotorDirectionCAN(uint8_t motorId, uint8_t dirMode) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx < 0) return false;
    uint8_t mode = (dirMode == MKS_DIR_CCW) ? MKS_DIR_CCW : MKS_DIR_CW;
    _canDirMode[idx] = mode;
    _dirSign[idx]    = (mode == MKS_DIR_CCW) ? -1 : 1;
    return sendFrameMKS(motorId, 0x86, &mode, 1);
}

uint8_t CommunicationManager::getMotorDirectionCAN(uint8_t motorId) const {
    int8_t idx = findMotorIndexById(motorId);
    return (idx >= 0) ? _canDirMode[idx] : MKS_DIR_CW;
}

bool CommunicationManager::setJointLimits(uint8_t motorId, float minDeg, float maxDeg, bool persistNvs) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx < 0 || !isfinite(minDeg) || !isfinite(maxDeg) || minDeg >= maxDeg) return false;

    _minAngleDeg[idx] = minDeg;
    _maxAngleDeg[idx] = maxDeg;

    if (persistNvs) {
        persistMotorLimitsNVS((uint8_t)idx);
    }
    return true;
}

float CommunicationManager::getMinAngleLimit(uint8_t motorId) const {
    int8_t idx = findMotorIndexById(motorId);
    return (idx >= 0) ? _minAngleDeg[idx] : -180.0f;
}

float CommunicationManager::getMaxAngleLimit(uint8_t motorId) const {
    int8_t idx = findMotorIndexById(motorId);
    return (idx >= 0) ? _maxAngleDeg[idx] : 180.0f;
}

void CommunicationManager::setDefaultSpeed(uint8_t motorId, float speedRpm, bool persistNvs) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx >= 0 && isfinite(speedRpm) && speedRpm > 0.0f) {
        _defaultSpeedRpm[idx] = speedRpm;
        if (persistNvs) persistMotorMotionDefaultsNVS((uint8_t)idx);
    }
}

void CommunicationManager::setDefaultSpeedAll(float speedRpm, bool persistNvs) {
    if (!isfinite(speedRpm) || speedRpm <= 0.0f) return;
    for (uint8_t i = 0; i < _activeMotorCount; i++) {
        _defaultSpeedRpm[i] = speedRpm;
        if (persistNvs) persistMotorMotionDefaultsNVS(i);
    }
}

float CommunicationManager::getDefaultSpeed(uint8_t motorId) const {
    int8_t idx = findMotorIndexById(motorId);
    return (idx >= 0) ? _defaultSpeedRpm[idx] : 4.0f;
}

void CommunicationManager::setDefaultAcceleration(uint8_t motorId, float accelDegSec2, bool persistNvs) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx >= 0 && isfinite(accelDegSec2) && accelDegSec2 >= 0.0f) {
        _defaultAccelDegSec2[idx] = accelDegSec2;
        if (persistNvs) persistMotorMotionDefaultsNVS((uint8_t)idx);
    }
}

void CommunicationManager::setDefaultAccelerationAll(float accelDegSec2, bool persistNvs) {
    if (!isfinite(accelDegSec2) || accelDegSec2 < 0.0f) return;
    for (uint8_t i = 0; i < _activeMotorCount; i++) {
        _defaultAccelDegSec2[i] = accelDegSec2;
        if (persistNvs) persistMotorMotionDefaultsNVS(i);
    }
}

float CommunicationManager::getDefaultAcceleration(uint8_t motorId) const {
    int8_t idx = findMotorIndexById(motorId);
    return (idx >= 0) ? _defaultAccelDegSec2[idx] : 12.0f;
}

void CommunicationManager::setAutoAlignOnBoot(bool enable) {
    _autoAlignOnBoot = enable;
    if (_prefs.begin(NVS_NAMESPACE, false)) {
        _prefs.putBool("auto_al", _autoAlignOnBoot);
        _prefs.end();
    }
}

void CommunicationManager::setAngleOffset(uint8_t motorId, float offsetDeg, bool persistNvs) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx < 0 || !isfinite(offsetDeg)) return;

    float deltaOffset = offsetDeg - _angleOffsetsDeg[idx];
    _angleOffsetsDeg[idx] = offsetDeg;
    _states[idx].angleDeg += deltaOffset;
    _savedAngleDeg[idx] += deltaOffset;
    _cmdTargetDeg[idx] += deltaOffset;

    if (persistNvs) {
        persistMotorOffsetNVS((uint8_t)idx);
        if (_magZeroValid[idx]) {
            persistMotorAngleNVS((uint8_t)idx);
        }
    }
}

void CommunicationManager::setAngleOffsets(const float* offsetsDeg, uint8_t count, bool persistNvs) {
    if (offsetsDeg == nullptr) return;
    uint8_t limit = (count < _activeMotorCount) ? count : _activeMotorCount;
    for (uint8_t i = 0; i < limit; i++) {
        setAngleOffset(_states[i].motorId, offsetsDeg[i], persistNvs);
    }
}

float CommunicationManager::getAngleOffset(uint8_t motorId) const {
    int8_t idx = findMotorIndexById(motorId);
    return (idx >= 0) ? _angleOffsetsDeg[idx] : 0.0f;
}

const MKSMotorState& CommunicationManager::getMotorState(uint8_t motorId) const {
    int8_t idx = findMotorIndexById(motorId);
    return _states[(idx >= 0) ? idx : 0];
}

// =========================================================================
// POSICIONES DE HOME (HOMEZERO, HOME, HOME_REST / HOMEREPOSO)
// =========================================================================
bool CommunicationManager::moveAllToPose(const float* targetPose, float speedRpm, float accelDegSec2) {
    if (!validatePoseStrict(targetPose, _activeMotorCount, true)) {
        return false;
    }

    for (uint8_t i = 0; i < _activeMotorCount; i++) {
        if (_states[i].stalled) {
            Serial.printf("ERR:MOTOR_STALLED,id=%u\n", _states[i].motorId);
            return false;
        }
    }

    bool allOk = true;
    for (uint8_t i = 0; i < _activeMotorCount; i++) {
        float vel  = (speedRpm > 0.0f)      ? speedRpm     : _defaultSpeedRpm[i];
        float acel = (accelDegSec2 >= 0.0f) ? accelDegSec2 : _defaultAccelDegSec2[i];

        allOk &= applyAbsAngle(_states[i].motorId, targetPose[i], vel, acel);
        _lastRosTarget[i] = targetPose[i];
        _hasRosTarget[i] = true;
    }
    return allOk;
}

bool CommunicationManager::goHomeZero(float speedRpm, float accelDegSec2) {
    float vel  = (speedRpm > 0.0f)      ? speedRpm     : HOME_DEFAULT_SPEED_RPM;
    float acel = (accelDegSec2 >= 0.0f) ? accelDegSec2 : HOME_DEFAULT_ACCEL_DEG_S2;
    return moveAllToPose(_poseHomeZero, vel, acel);
}

bool CommunicationManager::goHome(float speedRpm, float accelDegSec2) {
    float vel  = (speedRpm > 0.0f)      ? speedRpm     : HOME_DEFAULT_SPEED_RPM;
    float acel = (accelDegSec2 >= 0.0f) ? accelDegSec2 : HOME_DEFAULT_ACCEL_DEG_S2;
    return moveAllToPose(_poseHomeWork, vel, acel);
}

bool CommunicationManager::goHomeRest(float speedRpm, float accelDegSec2) {
    float vel  = (speedRpm > 0.0f)      ? speedRpm     : HOME_REST_DEFAULT_SPEED_RPM;
    float acel = (accelDegSec2 >= 0.0f) ? accelDegSec2 : HOME_REST_DEFAULT_ACCEL_DEG_S2;
    return moveAllToPose(_poseHomeRest, vel, acel);
}

bool CommunicationManager::setHomePose(const float* anglesDeg, uint8_t count, bool persistNvs) {
    if (!validatePoseStrict(anglesDeg, count, true)) return false;
    uint8_t limit = (count < NUM_MOTORS_CAN) ? count : NUM_MOTORS_CAN;
    for (uint8_t i = 0; i < limit; i++) {
        _poseHomeWork[i] = anglesDeg[i];
    }
    if (persistNvs) persistHomePosesNVS();
    return true;
}

bool CommunicationManager::setCurrentPoseAsHome(bool persistNvs) {
    float currentPose[NUM_MOTORS_CAN];
    for (uint8_t i = 0; i < NUM_MOTORS_CAN; i++) {
        currentPose[i] = _states[i].angleDeg;
    }
    if (!validatePoseStrict(currentPose, _activeMotorCount, true)) return false;

    for (uint8_t i = 0; i < _activeMotorCount; i++) {
        _poseHomeWork[i] = currentPose[i];
    }
    if (persistNvs) persistHomePosesNVS();
    return true;
}

bool CommunicationManager::setHomeRestPose(const float* anglesDeg, uint8_t count, bool persistNvs) {
    if (!validatePoseStrict(anglesDeg, count, true)) return false;
    uint8_t limit = (count < NUM_MOTORS_CAN) ? count : NUM_MOTORS_CAN;
    for (uint8_t i = 0; i < limit; i++) {
        _poseHomeRest[i] = anglesDeg[i];
    }
    _homeRestDefined = true;
    if (persistNvs) persistHomePosesNVS();
    return true;
}

bool CommunicationManager::setCurrentPoseAsHomeRest(bool persistNvs) {
    float currentPose[NUM_MOTORS_CAN];
    for (uint8_t i = 0; i < NUM_MOTORS_CAN; i++) {
        currentPose[i] = _states[i].angleDeg;
    }
    if (!validatePoseStrict(currentPose, _activeMotorCount, true)) return false;

    for (uint8_t i = 0; i < _activeMotorCount; i++) {
        _poseHomeRest[i] = currentPose[i];
    }
    _homeRestDefined = true;
    if (persistNvs) persistHomePosesNVS();
    return true;
}

// =========================================================================
// PERSISTENCIA NVS, VECTOR DE OFFSETS Y RECONSTRUCCIÓN UNIVUELTA (0x30)
// =========================================================================
void CommunicationManager::loadCalibrationFromNVS() {
    if (!_prefs.begin(NVS_NAMESPACE, true)) return;

    _autoAlignOnBoot = _prefs.getBool("auto_al", true);
    _homeRestDefined = _prefs.getBool("r_def", true);
    uint8_t hrVersion = _prefs.getUChar("hr_v", 0);

    char keyValid[8], keyMag[8], keyAng[8], keyOff[8], keySpd[8], keyAcc[8], keyCur[8];
    char keyHw[8], keyHr[8], keyMin[8], keyMax[8], keyDir[8], keyMod[8];

    for (uint8_t i = 0; i < NUM_MOTORS_CAN; i++) {
        snprintf(keyValid, sizeof(keyValid), "v_%u",   i);
        snprintf(keyMag,   sizeof(keyMag),   "mz_%u",  i);
        snprintf(keyAng,   sizeof(keyAng),   "ang_%u", i);
        snprintf(keyOff,   sizeof(keyOff),   "off_%u", i);
        snprintf(keySpd,   sizeof(keySpd),   "spd_%u", i);
        snprintf(keyAcc,   sizeof(keyAcc),   "acc_%u", i);
        snprintf(keyCur,   sizeof(keyCur),   "cur_%u", i);
        snprintf(keyHw,    sizeof(keyHw),    "hw_%u",  i);
        snprintf(keyHr,    sizeof(keyHr),    "hr_%u",  i);
        snprintf(keyMin,   sizeof(keyMin),   "min_%u", i);
        snprintf(keyMax,   sizeof(keyMax),   "max_%u", i);
        snprintf(keyDir,   sizeof(keyDir),   "dir_%u", i);
        snprintf(keyMod,   sizeof(keyMod),   "mod_%u", i);

        if (_prefs.isKey(keyMin) && _prefs.isKey(keyMax)) {
            float mn = _prefs.getFloat(keyMin, _minAngleDeg[i]);
            float mx = _prefs.getFloat(keyMax, _maxAngleDeg[i]);
            if (isfinite(mn) && isfinite(mx) && mn < mx) {
                _minAngleDeg[i] = mn;
                _maxAngleDeg[i] = mx;
            }
        }
        if (_prefs.isKey(keyOff)) {
            float off = _prefs.getFloat(keyOff, _angleOffsetsDeg[i]);
            if (isfinite(off)) _angleOffsetsDeg[i] = off;
        }
        if (_prefs.isKey(keySpd)) {
            float spd = _prefs.getFloat(keySpd, _defaultSpeedRpm[i]);
            if (isfinite(spd) && spd > 0.0f) _defaultSpeedRpm[i] = spd;
        }
        if (_prefs.isKey(keyAcc)) {
            float acc = _prefs.getFloat(keyAcc, _defaultAccelDegSec2[i]);
            if (isfinite(acc) && acc >= 0.0f) _defaultAccelDegSec2[i] = acc;
        }
        if (_prefs.isKey(keyCur)) {
            uint16_t cur = _prefs.getUShort(keyCur, _focProfiles[i].currentMa);
            if (cur >= 100 && cur <= 5200) _focProfiles[i].currentMa = cur;
        }
        if (_prefs.isKey(keyMod)) {
            uint8_t mod = _prefs.getUChar(keyMod, _focProfiles[i].workMode);
            if (mod <= MKS_MODE_SR_VFOC) _focProfiles[i].workMode = mod;
        }
        if (_prefs.isKey(keyHw)) {
            float hw = _prefs.getFloat(keyHw, _poseHomeWork[i]);
            if (isWithinJointLimits(i, hw, false)) _poseHomeWork[i] = hw;
        }
        // Solo carga hr_0..hr_4 si fueron guardados con hr_v >= 2; evita valores viejos (0,0,0,0)
        if (hrVersion >= 2 && _prefs.isKey(keyHr)) {
            float hr = _prefs.getFloat(keyHr, _poseHomeRest[i]);
            if (isWithinJointLimits(i, hr, false)) _poseHomeRest[i] = hr;
        }

        _magZeroValid[i]  = _prefs.getBool(keyValid, false);
        _magZeroRaw[i]    = _prefs.getUShort(keyMag, 0) & 0x3FFF;
        _savedAngleDeg[i] = _prefs.getFloat(keyAng, _angleOffsetsDeg[i]);

        int8_t savedDir = _prefs.getChar(keyDir, 0);
        if (_magZeroValid[i] && savedDir != _dirSign[i]) {
            _magZeroValid[i] = false;
        }

        if (!isfinite(_savedAngleDeg[i])) {
            _savedAngleDeg[i] = _angleOffsetsDeg[i];
            _magZeroValid[i] = false;
        }
    }

    _prefs.end();
}

void CommunicationManager::persistMotorCalibrationNVS(uint8_t idx) {
    if (idx >= NUM_MOTORS_CAN) return;
    if (!_prefs.begin(NVS_NAMESPACE, false)) return;

    char keyValid[8], keyMag[8], keyAng[8], keyOff[8], keyDir[8];
    snprintf(keyValid, sizeof(keyValid), "v_%u",   idx);
    snprintf(keyMag,   sizeof(keyMag),   "mz_%u",  idx);
    snprintf(keyAng,   sizeof(keyAng),   "ang_%u", idx);
    snprintf(keyOff,   sizeof(keyOff),   "off_%u", idx);
    snprintf(keyDir,   sizeof(keyDir),   "dir_%u", idx);

    _prefs.putBool(keyValid, _magZeroValid[idx]);
    _prefs.putUShort(keyMag, _magZeroRaw[idx] & 0x3FFF);
    _prefs.putFloat(keyAng, _savedAngleDeg[idx]);
    _prefs.putFloat(keyOff, _angleOffsetsDeg[idx]);
    _prefs.putChar(keyDir, _dirSign[idx]);
    _prefs.end();
}

void CommunicationManager::persistMotorOffsetNVS(uint8_t idx) {
    if (idx >= NUM_MOTORS_CAN) return;
    if (!_prefs.begin(NVS_NAMESPACE, false)) return;

    char keyOff[8];
    snprintf(keyOff, sizeof(keyOff), "off_%u", idx);
    _prefs.putFloat(keyOff, _angleOffsetsDeg[idx]);
    _prefs.end();
}

void CommunicationManager::persistMotorMotionDefaultsNVS(uint8_t idx) {
    if (idx >= NUM_MOTORS_CAN) return;
    if (!_prefs.begin(NVS_NAMESPACE, false)) return;

    char keySpd[8], keyAcc[8];
    snprintf(keySpd, sizeof(keySpd), "spd_%u", idx);
    snprintf(keyAcc, sizeof(keyAcc), "acc_%u", idx);
    _prefs.putFloat(keySpd, _defaultSpeedRpm[idx]);
    _prefs.putFloat(keyAcc, _defaultAccelDegSec2[idx]);
    _prefs.end();
}

void CommunicationManager::persistMotorCurrentNVS(uint8_t idx) {
    if (idx >= NUM_MOTORS_CAN) return;
    if (!_prefs.begin(NVS_NAMESPACE, false)) return;

    char keyCur[8];
    snprintf(keyCur, sizeof(keyCur), "cur_%u", idx);
    _prefs.putUShort(keyCur, _focProfiles[idx].currentMa);
    _prefs.end();
}

void CommunicationManager::persistMotorWorkModeNVS(uint8_t idx) {
    if (idx >= NUM_MOTORS_CAN) return;
    if (!_prefs.begin(NVS_NAMESPACE, false)) return;

    char keyMod[8];
    snprintf(keyMod, sizeof(keyMod), "mod_%u", idx);
    _prefs.putUChar(keyMod, _focProfiles[idx].workMode);
    _prefs.end();
}

void CommunicationManager::persistMotorLimitsNVS(uint8_t idx) {
    if (idx >= NUM_MOTORS_CAN) return;
    if (!_prefs.begin(NVS_NAMESPACE, false)) return;

    char keyMin[8], keyMax[8];
    snprintf(keyMin, sizeof(keyMin), "min_%u", idx);
    snprintf(keyMax, sizeof(keyMax), "max_%u", idx);
    _prefs.putFloat(keyMin, _minAngleDeg[idx]);
    _prefs.putFloat(keyMax, _maxAngleDeg[idx]);
    _prefs.end();
}

void CommunicationManager::persistHomePosesNVS() {
    if (!_prefs.begin(NVS_NAMESPACE, false)) return;

    _prefs.putBool("r_def", _homeRestDefined);
    _prefs.putUChar("hr_v", 2);
    char keyHw[8], keyHr[8];
    for (uint8_t i = 0; i < NUM_MOTORS_CAN; i++) {
        snprintf(keyHw, sizeof(keyHw), "hw_%u", i);
        snprintf(keyHr, sizeof(keyHr), "hr_%u", i);
        _prefs.putFloat(keyHw, _poseHomeWork[i]);
        _prefs.putFloat(keyHr, _poseHomeRest[i]);
    }
    _prefs.end();
}

void CommunicationManager::persistMotorAngleNVS(uint8_t idx) {
    if (idx >= NUM_MOTORS_CAN || !_magZeroValid[idx]) return;
    if (!_prefs.begin(NVS_NAMESPACE, false)) return;

    char keyAng[8];
    snprintf(keyAng, sizeof(keyAng), "ang_%u", idx);
    _prefs.putFloat(keyAng, _states[idx].angleDeg);
    _prefs.end();

    _savedAngleDeg[idx] = _states[idx].angleDeg;
}

void CommunicationManager::saveAllAnglesToNVS() {
    for (uint8_t i = 0; i < _activeMotorCount; i++) {
        if (_magZeroValid[i] && _bootRecovered[i]) {
            persistMotorAngleNVS(i);
            _axisDirty[i] = false;
            _axisMoving[i] = false;
        }
    }
}

void CommunicationManager::finalizePoseCalibration(uint8_t idx) {
    if (!_pendingPoseCalib[idx] || !_hasSingleTurn[idx] || !_hasMultiTurn[idx]) return;

    float knownAngleDeg = _pendingKnownAngleDeg[idx];
    float knownRawDeg   = knownAngleDeg - _angleOffsetsDeg[idx];
    int64_t knownRawCounts = outputDegToCounts64(idx, knownRawDeg);

    int64_t zeroMagCalc = ((int64_t)_lastSingleTurnRaw[idx] - knownRawCounts) % MKS_ENCODER_COUNTS_INT;
    if (zeroMagCalc < 0) zeroMagCalc += MKS_ENCODER_COUNTS_INT;

    _magZeroRaw[idx]   = (uint16_t)(zeroMagCalc & 0x3FFF);
    _magZeroValid[idx] = true;

    _offsetCounts[idx] = knownRawCounts - _lastMultiTurnRaw[idx];

    _states[idx].encoderTicks = knownRawCounts + outputDegToCounts64(idx, _angleOffsetsDeg[idx]);
    _states[idx].angleDeg     = knownAngleDeg;
    _savedAngleDeg[idx]       = knownAngleDeg;
    _cmdTargetDeg[idx]        = knownAngleDeg;

    _pendingPoseCalib[idx] = false;
    _bootRecovered[idx]    = true;
    _bootAligned[idx]      = true;
    _hasRosTarget[idx]     = false;
    _axisDirty[idx]        = false;
    _axisMoving[idx]       = false;
    _stillSinceMillis[idx] = 0;

    persistMotorCalibrationNVS(idx);
}

void CommunicationManager::tryRecoverZeroFromSingleTurn(uint8_t idx) {
    if (_bootRecovered[idx] || !_hasSingleTurn[idx] || !_hasMultiTurn[idx]) return;

    if (!_magZeroValid[idx]) {
        _offsetCounts[idx] = 0;
        _cmdTargetDeg[idx] = _states[idx].angleDeg;
        _bootRecovered[idx] = true;
        _bootAligned[idx] = true;
        return;
    }

    int32_t deltaMag = (int32_t)(_lastSingleTurnRaw[idx] & 0x3FFF) - (int32_t)(_magZeroRaw[idx] & 0x3FFF);
    int32_t modNow = (int32_t)(((deltaMag % MKS_ENCODER_COUNTS_INT) + MKS_ENCODER_COUNTS_INT) % MKS_ENCODER_COUNTS_INT);

    float savedRawDeg = _savedAngleDeg[idx] - _angleOffsetsDeg[idx];
    int64_t savedRawCounts = outputDegToCounts64(idx, savedRawDeg);
    int32_t modSaved = (int32_t)(((savedRawCounts % MKS_ENCODER_COUNTS_INT) + MKS_ENCODER_COUNTS_INT) % MKS_ENCODER_COUNTS_INT);

    int32_t diffCounts = modNow - modSaved;
    if (diffCounts > (MKS_ENCODER_COUNTS_INT / 2)) {
        diffCounts -= MKS_ENCODER_COUNTS_INT;
    } else if (diffCounts < -(MKS_ENCODER_COUNTS_INT / 2)) {
        diffCounts += MKS_ENCODER_COUNTS_INT;
    }

    int64_t reconstructedRawCounts = savedRawCounts + (int64_t)diffCounts;
    _offsetCounts[idx] = reconstructedRawCounts - _lastMultiTurnRaw[idx];

    int64_t totalWithOffset = reconstructedRawCounts + outputDegToCounts64(idx, _angleOffsetsDeg[idx]);
    _states[idx].encoderTicks = totalWithOffset;
    _states[idx].angleDeg = countsToOutputDeg(idx, reconstructedRawCounts) + _angleOffsetsDeg[idx];
    _cmdTargetDeg[idx] = _states[idx].angleDeg;
    _bootRecovered[idx] = true;

    if (_autoAlignOnBoot && !_bootAligned[idx] && !_states[idx].stalled) {
        _bootAligned[idx] = true;
        if (validateSingleAxisMoveStrict(idx, _savedAngleDeg[idx], false)) {
            float errorToCalibrated = fabsf(_states[idx].angleDeg - _savedAngleDeg[idx]);
            if (errorToCalibrated > BOOT_ALIGN_DEADBAND_DEG) {
                float alignRpm = BOOT_ALIGN_SPEED_DEG_S / 6.0f;
                applyAbsAngle(_states[idx].motorId, _savedAngleDeg[idx], alignRpm, _defaultAccelDegSec2[idx]);
            }
        }
    } else {
        _bootAligned[idx] = true;
    }
}

void CommunicationManager::updateNVSSaveLogic() {
    uint32_t nowMillis = millis();

    for (uint8_t i = 0; i < _activeMotorCount; i++) {
        MKSMotorState& st = _states[i];
        if (!st.online || !_magZeroValid[i] || !_bootRecovered[i]) continue;

        bool isStopped = (fabsf(st.speedRpm) <= 0.08f);

        if ((_axisDirty[i] || _axisMoving[i]) &&
            (st.angleErrorDeg >= NVS_EMERGENCY_ERR_DEG || st.stalled)) {
            if (fabsf(st.angleDeg - _savedAngleDeg[i]) >= 0.05f) {
                persistMotorAngleNVS(i);
            }
            _axisDirty[i] = false;
            _axisMoving[i] = false;
            _stillSinceMillis[i] = 0;
            continue;
        }

        if (!isStopped) {
            _axisMoving[i] = true;
            _axisDirty[i] = true;
            _stillSinceMillis[i] = 0;
        } else if (_axisDirty[i]) {
            if (_stillSinceMillis[i] == 0) {
                _stillSinceMillis[i] = nowMillis;
            } else if ((nowMillis - _stillSinceMillis[i]) >= NVS_SETTLE_TIME_MS) {
                if (fabsf(st.angleDeg - _savedAngleDeg[i]) >= NVS_MIN_SAVE_DELTA_DEG) {
                    persistMotorAngleNVS(i);
                }
                _axisDirty[i] = false;
                _axisMoving[i] = false;
                _stillSinceMillis[i] = 0;
            }
        }
    }
}

void CommunicationManager::printNVSInfo() {
    for (uint8_t i = 0; i < _activeMotorCount; i++) {
        Serial.printf("NVS:%u,%u,%u,%.3f,%.3f,%.3f,%u\n",
                      _states[i].motorId,
                      _magZeroValid[i] ? 1 : 0,
                      _magZeroRaw[i],
                      _angleOffsetsDeg[i],
                      _savedAngleDeg[i],
                      _states[i].angleDeg,
                      _bootRecovered[i] ? 1 : 0);
    }
}

void CommunicationManager::printMotionInfo() {
    for (uint8_t i = 0; i < _activeMotorCount; i++) {
        Serial.printf("MOTION:%u,spd=%.2f_rpm,accel=%.2f_deg_s2\n",
                      _states[i].motorId,
                      _defaultSpeedRpm[i],
                      _defaultAccelDegSec2[i]);
    }
}

void CommunicationManager::printHardwareInfo() {
    for (uint8_t i = 0; i < _activeMotorCount; i++) {
        Serial.printf("HW:%u,mode=%u(%s),curr=%u_mA,dir_sign=%+d,can0x86=0x%02X(%s)\n",
                      _states[i].motorId,
                      _focProfiles[i].workMode,
                      workModeToStr(_focProfiles[i].workMode),
                      _focProfiles[i].currentMa,
                      _dirSign[i],
                      _canDirMode[i],
                      (_canDirMode[i] == MKS_DIR_CCW) ? "CCW" : "CW");
    }
}

void CommunicationManager::printLimitsInfo() {
    for (uint8_t i = 0; i < _activeMotorCount; i++) {
        Serial.printf("LIMITS:%u,%.2f,%.2f\n",
                      _states[i].motorId,
                      _minAngleDeg[i],
                      _maxAngleDeg[i]);
    }
}

void CommunicationManager::printHomeInfo() {
    Serial.printf("HOMEZERO:%.2f,%.2f,%.2f,%.2f,%.2f\n",
                  _poseHomeZero[0], _poseHomeZero[1], _poseHomeZero[2], _poseHomeZero[3], _poseHomeZero[4]);
    Serial.printf("HOME:%.2f,%.2f,%.2f,%.2f,%.2f\n",
                  _poseHomeWork[0], _poseHomeWork[1], _poseHomeWork[2], _poseHomeWork[3], _poseHomeWork[4]);
    Serial.printf("HOME_REST(def=%u):%.2f,%.2f,%.2f,%.2f,%.2f\n",
                  _homeRestDefined ? 1 : 0,
                  _poseHomeRest[0], _poseHomeRest[1], _poseHomeRest[2], _poseHomeRest[3], _poseHomeRest[4]);
}

// =========================================================================
// CONVERSIONES CINEMÁTICAS Y UNIDADES MKS
// =========================================================================
uint8_t CommunicationManager::accelDegSec2ToMKSByte(uint8_t idx, float accelDegSec2) const {
    if (accelDegSec2 <= 0.0f) return 0; // 0 = sin rampa (máxima respuesta)
    float accelOutputRpmS = accelDegSec2 / 6.0f;
    float accelMotorRpmS  = accelOutputRpmS * _gearRatios[idx];
    if (accelMotorRpmS <= 0.0f) return 1;

    float accFloat = 256.0f - (20000.0f / accelMotorRpmS);
    return (uint8_t)constrain(roundf(accFloat), 1.0f, 255.0f);
}

int64_t CommunicationManager::outputDegToCounts64(uint8_t idx, float degOutput) const {
    double counts = ((double)degOutput * (double)_gearRatios[idx] * MKS_ENCODER_RES) / 360.0;
    return (int64_t)llround(counts);
}

float CommunicationManager::countsToOutputDeg(uint8_t idx, int64_t counts) const {
    return (float)(((double)counts * 360.0) / (MKS_ENCODER_RES * (double)_gearRatios[idx]));
}

int32_t CommunicationManager::outputDegToMotorCounts24(uint8_t idx, float degOutput) const {
    double counts = ((double)degOutput * (double)_gearRatios[idx] * MKS_ENCODER_RES) / 360.0;
    int64_t rounded = (int64_t)llround(counts);
    if (rounded > MKS_MAX_AXIS_COUNTS)  rounded = MKS_MAX_AXIS_COUNTS;
    if (rounded < -MKS_MAX_AXIS_COUNTS) rounded = -MKS_MAX_AXIS_COUNTS;
    return (int32_t)rounded;
}

uint16_t CommunicationManager::outputRpmToMotorRpm(uint8_t idx, float rpmOutput, uint16_t minRpm) const {
    float rpmMotor = fabsf(rpmOutput) * _gearRatios[idx];
    return (uint16_t)constrain(roundf(rpmMotor), (float)minRpm, 3000.0f);
}

// =========================================================================
// TRANSPORTE CAN MKS
// =========================================================================
bool CommunicationManager::sendFrameMKS(uint8_t motorId, uint8_t cmdCode, const uint8_t* payload, uint8_t payloadLen) {
    if (!_sysConfig.isCANReady() || payloadLen > 6) return false;

    twai_message_t frame = {};
    frame.identifier = motorId;
    frame.extd = 0;
    frame.rtr = 0;
    frame.data_length_code = payloadLen + 2;

    frame.data[0] = cmdCode;
    uint16_t sum = motorId + cmdCode;

    for (uint8_t i = 0; i < payloadLen; i++) {
        frame.data[i + 1] = payload[i];
        sum += payload[i];
    }

    frame.data[payloadLen + 1] = (uint8_t)(sum & 0xFF);

    return (twai_transmit(&frame, pdMS_TO_TICKS(5)) == ESP_OK);
}

bool CommunicationManager::validateChecksumMKS(const twai_message_t& frame) const {
    if (frame.data_length_code < 2 || frame.data_length_code > 8) return false;
    uint16_t sum = (uint16_t)frame.identifier;
    for (uint8_t i = 0; i < frame.data_length_code - 1; i++) {
        sum += frame.data[i];
    }
    return ((uint8_t)(sum & 0xFF) == frame.data[frame.data_length_code - 1]);
}

// =========================================================================
// ÓRDENES CAN AL MKS (CON BLOQUEO ESTRICTO E INVERSIÓN ANGULAR)
// =========================================================================
bool CommunicationManager::setZeroHome(uint8_t motorId) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx < 0) return false;

    _pendingZeroCalib[idx] = true;
    _pendingPoseCalib[idx] = false;
    _velModeActive[idx] = false;
    requestSingleTurnAngle(motorId);

    bool ok = sendFrameMKS(motorId, 0x92, nullptr, 0);
    if (ok) {
        _offsetCounts[idx] = 0;
        _bootRecovered[idx] = true;
        _bootAligned[idx] = true;
        _lastMultiTurnRaw[idx] = 0;
        _hasMultiTurn[idx] = true;

        _states[idx].encoderTicks = outputDegToCounts64((uint8_t)idx, _angleOffsetsDeg[idx]);
        _states[idx].angleDeg = _angleOffsetsDeg[idx];
        _states[idx].pulses = 0;
        _savedAngleDeg[idx] = _angleOffsetsDeg[idx];
        _cmdTargetDeg[idx]  = _angleOffsetsDeg[idx];

        _lastEncoderPos[idx] = 0;
        _hasRosTarget[idx] = false;
        _axisDirty[idx] = false;
        _axisMoving[idx] = false;
        _stillSinceMillis[idx] = 0;

        requestSingleTurnAngle(motorId);
    }
    return ok;
}

bool CommunicationManager::setZeroHomeAll() {
    bool allOk = true;
    for (uint8_t i = 0; i < _activeMotorCount; i++) {
        allOk &= setZeroHome(_states[i].motorId);
    }
    return allOk;
}

bool CommunicationManager::calibrateMotorAtKnownAngle(uint8_t motorId, float knownAngleDeg) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx < 0 || !isfinite(knownAngleDeg)) return false;

    _pendingZeroCalib[idx] = false;
    _pendingPoseCalib[idx] = true;
    _pendingKnownAngleDeg[idx] = knownAngleDeg;

    if (_hasSingleTurn[idx] && _hasMultiTurn[idx]) {
        finalizePoseCalibration((uint8_t)idx);
        return true;
    }

    bool ok = true;
    ok &= requestSingleTurnAngle(motorId);
    ok &= requestAngleAbsolute(motorId);
    return ok;
}

bool CommunicationManager::calibrateAtKnownPose(const float* knownAnglesDeg, uint8_t count) {
    if (knownAnglesDeg == nullptr) return false;
    uint8_t limit = (count < _activeMotorCount) ? count : _activeMotorCount;
    bool allOk = true;
    for (uint8_t i = 0; i < limit; i++) {
        allOk &= calibrateMotorAtKnownAngle(_states[i].motorId, knownAnglesDeg[i]);
    }
    return allOk;
}

bool CommunicationManager::applyRelAngle(uint8_t motorId, float deltaAngleDeg) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx < 0) return false;
    return applyRelAngle(motorId, deltaAngleDeg, _defaultSpeedRpm[idx], _defaultAccelDegSec2[idx]);
}

bool CommunicationManager::applyRelAngle(uint8_t motorId, float deltaAngleDeg, float speedRpm, float accelDegSec2) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx < 0 || _states[idx].stalled || !isfinite(deltaAngleDeg)) return false;

    float projectedTargetDeg = _states[idx].angleDeg + deltaAngleDeg;

    if (!validateSingleAxisMoveStrict((uint8_t)idx, projectedTargetDeg, true)) {
        return false;
    }

    float useSpeed = (speedRpm > 0.0f) ? speedRpm : _defaultSpeedRpm[idx];
    float useAccel = (accelDegSec2 >= 0.0f) ? accelDegSec2 : _defaultAccelDegSec2[idx];

    int32_t userRelCounts = outputDegToMotorCounts24((uint8_t)idx, deltaAngleDeg);
    if (userRelCounts == 0) return true;

    int32_t relCounts = (int32_t)_dirSign[idx] * userRelCounts;

    uint16_t motorRpm = outputRpmToMotorRpm((uint8_t)idx, useSpeed, 1);
    uint8_t  accByte  = accelDegSec2ToMKSByte((uint8_t)idx, useAccel);

    uint8_t payload[6] = {
        (uint8_t)((motorRpm >> 8) & 0xFF),
        (uint8_t)(motorRpm & 0xFF),
        accByte,
        (uint8_t)((relCounts >> 16) & 0xFF),
        (uint8_t)((relCounts >> 8) & 0xFF),
        (uint8_t)(relCounts & 0xFF)
    };

    _velModeActive[idx] = false;
    bool ok = sendFrameMKS(motorId, 0xF4, payload, 6);
    if (ok) {
        _cmdTargetDeg[idx] = projectedTargetDeg;
        _axisDirty[idx] = true;
        _stillSinceMillis[idx] = 0;
    }
    return ok;
}

bool CommunicationManager::applyAbsAngle(uint8_t motorId, float targetAngleDeg) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx < 0) return false;
    return applyAbsAngle(motorId, targetAngleDeg, _defaultSpeedRpm[idx], _defaultAccelDegSec2[idx]);
}

bool CommunicationManager::applyAbsAngle(uint8_t motorId, float targetAngleDeg, float speedRpm, float accelDegSec2) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx < 0 || _states[idx].stalled || !isfinite(targetAngleDeg)) return false;

    if (!validateSingleAxisMoveStrict((uint8_t)idx, targetAngleDeg, true)) {
        return false;
    }

    float useSpeed = (speedRpm > 0.0f) ? speedRpm : _defaultSpeedRpm[idx];
    float useAccel = (accelDegSec2 >= 0.0f) ? accelDegSec2 : _defaultAccelDegSec2[idx];

    float rawTargetDeg    = targetAngleDeg - _angleOffsetsDeg[idx];
    int64_t targetCounts  = outputDegToCounts64((uint8_t)idx, rawTargetDeg);
    int64_t userMksRaw    = targetCounts - _offsetCounts[idx];
    int64_t hwMksRaw      = (int64_t)_dirSign[idx] * userMksRaw;

    if (hwMksRaw > MKS_MAX_AXIS_COUNTS)  hwMksRaw = MKS_MAX_AXIS_COUNTS;
    if (hwMksRaw < -MKS_MAX_AXIS_COUNTS) hwMksRaw = -MKS_MAX_AXIS_COUNTS;
    int32_t absCounts = (int32_t)hwMksRaw;

    uint16_t motorRpm = outputRpmToMotorRpm((uint8_t)idx, useSpeed, 1);
    uint8_t  accByte  = accelDegSec2ToMKSByte((uint8_t)idx, useAccel);

    uint8_t payload[6] = {
        (uint8_t)((motorRpm >> 8) & 0xFF),
        (uint8_t)(motorRpm & 0xFF),
        accByte,
        (uint8_t)((absCounts >> 16) & 0xFF),
        (uint8_t)((absCounts >> 8) & 0xFF),
        (uint8_t)(absCounts & 0xFF)
    };

    _velModeActive[idx] = false;
    bool ok = sendFrameMKS(motorId, 0xF5, payload, 6);
    if (ok) {
        _cmdTargetDeg[idx] = targetAngleDeg;
        _axisDirty[idx] = true;
        _stillSinceMillis[idx] = 0;
    }
    return ok;
}

bool CommunicationManager::applySpeed(uint8_t motorId, float speedRpm) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx < 0) return false;
    return applySpeed(motorId, speedRpm, _defaultAccelDegSec2[idx]);
}

bool CommunicationManager::applySpeed(uint8_t motorId, float speedRpm, float accelDegSec2) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx < 0 || _states[idx].stalled || !isfinite(speedRpm)) return false;

    if ((speedRpm > 0.0f && _states[idx].angleDeg >= _maxAngleDeg[idx]) ||
        (speedRpm < 0.0f && _states[idx].angleDeg <= _minAngleDeg[idx])) {
        Serial.printf("ERR:LIMIT_EXCEEDED,id=%u,cur=%.2f,min=%.2f,max=%.2f\n",
                      motorId, _states[idx].angleDeg, _minAngleDeg[idx], _maxAngleDeg[idx]);
        applyStop(motorId);
        return false;
    }

    float useAccel = (accelDegSec2 >= 0.0f) ? accelDegSec2 : _defaultAccelDegSec2[idx];
    uint8_t accByte = accelDegSec2ToMKSByte((uint8_t)idx, useAccel);
    float signedMotorRpm = (float)_dirSign[idx] * speedRpm * _gearRatios[idx];

    uint8_t dir = (signedMotorRpm >= 0.0f) ? 1 : 0;
    uint16_t absMotorRpm = (uint16_t)constrain(roundf(fabsf(signedMotorRpm)), 0.0f, 3000.0f);

    uint8_t payload[3] = {
        (uint8_t)(((dir & 0x01) << 7) | ((absMotorRpm >> 8) & 0x0F)),
        (uint8_t)(absMotorRpm & 0xFF),
        accByte
    };

    _velModeActive[idx] = (absMotorRpm > 0);
    _velModeSign[idx]   = (speedRpm >= 0.0f) ? 1 : -1;

    bool ok = sendFrameMKS(motorId, 0xF6, payload, 3);
    if (ok) {
        _axisDirty[idx] = true;
        _stillSinceMillis[idx] = 0;
    }
    return ok;
}

bool CommunicationManager::applyStop(uint8_t motorId) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx < 0) return false;
    _velModeActive[idx] = false;
    _cmdTargetDeg[idx]  = _states[idx].angleDeg;
    _hasRosTarget[idx]  = false;
    _axisDirty[idx]     = true;
    _stillSinceMillis[idx] = 0;
    return sendFrameMKS(motorId, 0xF7, nullptr, 0);
}

bool CommunicationManager::applyStopAll() {
    bool allOk = true;
    for (uint8_t i = 0; i < _activeMotorCount; i++) {
        _velModeActive[i] = false;
        _cmdTargetDeg[i]  = _states[i].angleDeg;
        _hasRosTarget[i]  = false;
        _axisDirty[i]     = true;
        _stillSinceMillis[i] = 0;
        allOk &= sendFrameMKS(_states[i].motorId, 0xF7, nullptr, 0);
    }
    return allOk;
}

bool CommunicationManager::setMotorEnable(uint8_t motorId, bool enable) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx < 0) return false;
    uint8_t en = enable ? 0x01 : 0x00;
    bool ok = sendFrameMKS(motorId, 0xF3, &en, 1);
    if (ok) _states[idx].enabled = enable;
    return ok;
}

bool CommunicationManager::releaseStallProtection(uint8_t motorId, bool setZeroAfter) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx < 0) return false;
    _setZeroOnUnlock[idx] = setZeroAfter;
    return sendFrameMKS(motorId, 0x3D, nullptr, 0);
}

bool CommunicationManager::setMotorCurrentMA(uint8_t motorId, uint16_t currentMa, bool persistNvs) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx < 0) return false;

    uint16_t clamped = constrain(currentMa, 100, 5200);
    _focProfiles[idx].currentMa = clamped;
    if (persistNvs) persistMotorCurrentNVS((uint8_t)idx);

    uint8_t payload[2] = {
        (uint8_t)((clamped >> 8) & 0xFF),
        (uint8_t)(clamped & 0xFF)
    };
    return sendFrameMKS(motorId, 0x83, payload, 2);
}

bool CommunicationManager::setMotorMicrosteps(uint8_t motorId, uint8_t microsteps) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx < 0) return false;

    _focProfiles[idx].microsteps = microsteps;
    return sendFrameMKS(motorId, 0x84, &microsteps, 1);
}

bool CommunicationManager::applyFOCProfile(uint8_t motorId) {
    int8_t idx = findMotorIndexById(motorId);
    if (idx < 0) return false;

    bool ok = true;
    ok &= setMotorWorkMode(motorId, _focProfiles[idx].workMode, false);
    ok &= setMotorCurrentMA(motorId, _focProfiles[idx].currentMa, false);
    ok &= setMotorMicrosteps(motorId, _focProfiles[idx].microsteps);
    ok &= setMotorDirectionCAN(motorId, _canDirMode[idx]);

    uint8_t protectEn = 1;
    ok &= sendFrameMKS(motorId, 0x88, &protectEn, 1);

    uint8_t canResp[2] = {1, 1};
    ok &= sendFrameMKS(motorId, 0x8C, canResp, 2);
    return ok;
}

// =========================================================================
// CONSULTAS CAN AL MKS
// =========================================================================
bool CommunicationManager::requestSingleTurnAngle(uint8_t motorId) {
    return sendFrameMKS(motorId, 0x30, nullptr, 0);
}

bool CommunicationManager::requestAngleError(uint8_t motorId) {
    return sendFrameMKS(motorId, 0x39, nullptr, 0);
}

bool CommunicationManager::requestEnableStatus(uint8_t motorId) {
    return sendFrameMKS(motorId, 0x3A, nullptr, 0);
}

bool CommunicationManager::requestStallStatus(uint8_t motorId) {
    return sendFrameMKS(motorId, 0x3E, nullptr, 0);
}

bool CommunicationManager::requestMotorStatus(uint8_t motorId) {
    return sendFrameMKS(motorId, 0xF1, nullptr, 0);
}

bool CommunicationManager::requestSpeed(uint8_t motorId) {
    return sendFrameMKS(motorId, 0x32, nullptr, 0);
}

bool CommunicationManager::requestAngleAbsolute(uint8_t motorId) {
    return sendFrameMKS(motorId, 0x31, nullptr, 0);
}

bool CommunicationManager::requestPulses(uint8_t motorId) {
    return sendFrameMKS(motorId, 0x33, nullptr, 0);
}

// =========================================================================
// POLLING ROUND-ROBIN Y DECODIFICACIÓN RX CAN
// =========================================================================
void CommunicationManager::pollNextMotorCAN() {
    if (_activeMotorCount == 0) return;

    MKSMotorState& st = _states[_pollMotorIdx];
    uint8_t id = st.motorId;

    if (!st.online) {
        if (!_bootRecovered[_pollMotorIdx]) {
            if ((_pollQueryStep & 0x01) == 0) requestSingleTurnAngle(id);
            else                              requestAngleAbsolute(id);
        } else {
            requestStallStatus(id);
        }
    } else if (!_bootRecovered[_pollMotorIdx] || _pendingZeroCalib[_pollMotorIdx] || _pendingPoseCalib[_pollMotorIdx]) {
        if ((_pollQueryStep & 0x01) == 0) requestSingleTurnAngle(id);
        else                              requestAngleAbsolute(id);
    } else {
        switch (_pollQueryStep) {
            case 0: requestAngleAbsolute(id); break;
            case 1: requestSpeed(id);         break;
            case 2: requestAngleError(id);    break;
            case 3: requestAngleAbsolute(id); break;
            case 4: requestPulses(id);        break;
            case 5: requestStallStatus(id);   break;
            case 6: requestEnableStatus(id);  break;
            case 7: requestMotorStatus(id);   break;
        }
    }

    _pollMotorIdx++;
    if (_pollMotorIdx >= _activeMotorCount) {
        _pollMotorIdx = 0;
        _pollQueryStep = (_pollQueryStep + 1) % 8;
    }
}

void CommunicationManager::processIncomingCAN() {
    twai_message_t rx;
    while (twai_receive(&rx, 0) == ESP_OK) {
        int8_t idx = findMotorIndexById((uint8_t)rx.identifier);
        if (idx < 0 || !validateChecksumMKS(rx)) continue;

        MKSMotorState& st = _states[idx];
        st.lastRxMillis = millis();
        st.online = true;

        uint8_t cmd = rx.data[0];

        if (cmd == 0x30 && (rx.data_length_code == 8 || rx.data_length_code == 4)) {
            uint16_t rawHw = 0;
            if (rx.data_length_code == 8) {
                rawHw = ((uint16_t)rx.data[5] << 8) | (uint16_t)rx.data[6];
            } else {
                rawHw = ((uint16_t)rx.data[1] << 8) | (uint16_t)rx.data[2];
            }
            rawHw &= 0x3FFF;

            uint16_t magRaw = (_dirSign[idx] < 0)
                                ? (uint16_t)((MKS_ENCODER_COUNTS_INT - rawHw) & 0x3FFF)
                                : rawHw;

            _lastSingleTurnRaw[idx] = magRaw;
            _hasSingleTurn[idx] = true;

            if (_pendingZeroCalib[idx]) {
                _magZeroRaw[idx] = magRaw;
                _magZeroValid[idx] = true;
                _savedAngleDeg[idx] = _angleOffsetsDeg[idx];
                _pendingZeroCalib[idx] = false;
                persistMotorCalibrationNVS((uint8_t)idx);
            } else if (_pendingPoseCalib[idx]) {
                finalizePoseCalibration((uint8_t)idx);
            } else if (!_bootRecovered[idx]) {
                tryRecoverZeroFromSingleTurn((uint8_t)idx);
            }
        }
        else if (cmd == 0x31 && rx.data_length_code == 8) {
            uint32_t nowMicros = micros();
            uint64_t raw48 = ((uint64_t)rx.data[1] << 40) |
                             ((uint64_t)rx.data[2] << 32) |
                             ((uint64_t)rx.data[3] << 24) |
                             ((uint64_t)rx.data[4] << 16) |
                             ((uint64_t)rx.data[5] << 8)  |
                             ((uint64_t)rx.data[6]);
            if (raw48 & 0x0000800000000000ULL) {
                raw48 |= 0xFFFF000000000000ULL;
            }
            int64_t posHw = (int64_t)raw48;
            int64_t pos   = (int64_t)_dirSign[idx] * posHw;
            _lastMultiTurnRaw[idx] = pos;
            _hasMultiTurn[idx] = true;

            if (_pendingPoseCalib[idx]) {
                finalizePoseCalibration((uint8_t)idx);
            } else if (!_bootRecovered[idx]) {
                tryRecoverZeroFromSingleTurn((uint8_t)idx);
            }

            int64_t calibratedCounts = pos + _offsetCounts[idx];
            st.encoderTicks = calibratedCounts + outputDegToCounts64((uint8_t)idx, _angleOffsetsDeg[idx]);
            st.angleDeg = countsToOutputDeg((uint8_t)idx, calibratedCounts) + _angleOffsetsDeg[idx];

            if (_velModeActive[idx]) {
                float livePose[NUM_MOTORS_CAN];
                for (uint8_t k = 0; k < NUM_MOTORS_CAN; k++) {
                    livePose[k] = _states[k].angleDeg;
                }
                if ((_velModeSign[idx] > 0 && st.angleDeg >= _maxAngleDeg[idx]) ||
                    (_velModeSign[idx] < 0 && st.angleDeg <= _minAngleDeg[idx]) ||
                    !validateCoupledGeometry(livePose, false)) {
                    applyStop(st.motorId);
                }
            }

            if (_firstReadReady[idx]) {
                uint32_t dt = nowMicros - _lastReadMicros[idx];
                if (dt >= 2000 && st.speedRpm == 0.0f) {
                    int64_t dTicks = pos - _lastEncoderPos[idx];
                    float rpmOut = (((float)dTicks / (float)MKS_ENCODER_RES) * (60.0f / ((float)dt / 1e6f))) / _gearRatios[idx];
                    if (fabsf(rpmOut) > 0.01f) st.speedRpm = rpmOut;
                }
            }
            _lastEncoderPos[idx] = pos;
            _lastReadMicros[idx] = nowMicros;
            _firstReadReady[idx] = true;
        }
        else if (cmd == 0x32 && rx.data_length_code == 4) {
            int16_t motorRpm = (int16_t)(((uint16_t)rx.data[1] << 8) | (uint16_t)rx.data[2]);
            st.speedRpm = ((float)_dirSign[idx] * (float)motorRpm) / _gearRatios[idx];
        }
        else if (cmd == 0x33 && rx.data_length_code == 6) {
            uint32_t raw32 = ((uint32_t)rx.data[1] << 24) |
                             ((uint32_t)rx.data[2] << 16) |
                             ((uint32_t)rx.data[3] << 8)  |
                             ((uint32_t)rx.data[4]);
            st.pulses = (int32_t)_dirSign[idx] * (int32_t)raw32;
        }
        else if (cmd == 0x39 && rx.data_length_code == 6) {
            uint32_t errU32 = ((uint32_t)rx.data[1] << 24) |
                              ((uint32_t)rx.data[2] << 16) |
                              ((uint32_t)rx.data[3] << 8)  |
                              ((uint32_t)rx.data[4]);
            int32_t errRaw = (int32_t)errU32;
            st.angleErrorDeg = (fabsf((float)errRaw) * 360.0f) / 51200.0f;

            if (st.stalled || !st.enabled) {
                st.estimatedCurrentMa = 0.0f;
            } else {
                float demand = constrain(st.angleErrorDeg / 1.8f, 0.0f, 1.0f);
                float instMa = demand * (float)_focProfiles[idx].currentMa;
                st.estimatedCurrentMa = (0.30f * instMa) + (0.70f * st.estimatedCurrentMa);
            }
        }
        else if (cmd == 0x3A && rx.data_length_code == 3) {
            st.enabled = (rx.data[1] == 0x01);
        }
        else if (cmd == 0x3E && rx.data_length_code == 3) {
            st.stalled = (rx.data[1] == 0x01);
            if (st.stalled) {
                _velModeActive[idx] = false;
                st.estimatedCurrentMa = 0.0f;
            }
        }
        else if (cmd == 0x3D && rx.data_length_code == 3) {
            if (rx.data[1] == 0x01) {
                st.stalled = false;
                setMotorEnable(st.motorId, true);
                if (_setZeroOnUnlock[idx]) {
                    _setZeroOnUnlock[idx] = false;
                    setZeroHome(st.motorId);
                }
            } else {
                _setZeroOnUnlock[idx] = false;
            }
        }
        else if (cmd == 0xF1 && rx.data_length_code == 3) {
            st.motionStatus = rx.data[1];
        }
        else if ((cmd == 0xF4 || cmd == 0xF5) && rx.data_length_code == 3) {
            st.motionStatus = rx.data[1];
        }
    }
}

// =========================================================================
// INTERFAZ SERIAL CON ROS 2 Y CONSOLA MANUAL
// =========================================================================
void CommunicationManager::processSerialROS() {
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (_serialIdx > 0) {
                _serialBuffer[_serialIdx] = '\0';
                handleSerialLine(_serialBuffer);
                _serialIdx = 0;
            }
        } else if (_serialIdx < sizeof(_serialBuffer) - 1) {
            _serialBuffer[_serialIdx++] = c;
        }
    }
}

void CommunicationManager::handleSerialLine(char* line) {
    while (*line == ' ' || *line == '\t') line++;
    if (*line == '\0') return;

    const char* args = nullptr;

    // 1) Movimiento absoluto individual: ABS:id,angulo[,velocidad_rpm[,aceleracion_deg_s2]]
    if (strncasecmp(line, "ABS:", 4) == 0) {
        float v[4] = {0};
        uint8_t n = parseFloatArgs(line + 4, v, 4);
        if (n >= 2) {
            uint8_t id = (uint8_t)lroundf(v[0]);
            int8_t idx = findMotorIndexById(id);
            if (idx >= 0) {
                float vel  = (n >= 3 && v[2] > 0.0f)  ? v[2] : _defaultSpeedRpm[idx];
                float acel = (n >= 4 && v[3] >= 0.0f) ? v[3] : _defaultAccelDegSec2[idx];
                applyAbsAngle(id, v[1], vel, acel);
            }
        }
        return;
    }

    // 2) Movimiento relativo individual: REL:id,delta_angulo[,velocidad_rpm[,aceleracion_deg_s2]]
    if (strncasecmp(line, "REL:", 4) == 0) {
        float v[4] = {0};
        uint8_t n = parseFloatArgs(line + 4, v, 4);
        if (n >= 2) {
            uint8_t id = (uint8_t)lroundf(v[0]);
            int8_t idx = findMotorIndexById(id);
            if (idx >= 0) {
                float vel  = (n >= 3 && v[2] > 0.0f)  ? v[2] : _defaultSpeedRpm[idx];
                float acel = (n >= 4 && v[3] >= 0.0f) ? v[3] : _defaultAccelDegSec2[idx];
                applyRelAngle(id, v[1], vel, acel);
            }
        }
        return;
    }

    // 3) Movimiento por velocidad individual: VEL:id,velocidad_rpm[,aceleracion_deg_s2]
    if (strncasecmp(line, "VEL:", 4) == 0) {
        float v[3] = {0};
        uint8_t n = parseFloatArgs(line + 4, v, 3);
        if (n >= 2) {
            uint8_t id = (uint8_t)lroundf(v[0]);
            int8_t idx = findMotorIndexById(id);
            if (idx >= 0) {
                float acel = (n >= 3 && v[2] >= 0.0f) ? v[2] : _defaultAccelDegSec2[idx];
                applySpeed(id, v[1], acel);
            }
        }
        return;
    }

    // 4) Movimiento absoluto simultáneo de todos los ejes (BLOQUEO ESTRICTO GLOBAL):
    //    CMD:a1,a2,a3,a4[,a5][,velocidad_rpm[,aceleracion_deg_s2]]
    if (strncasecmp(line, "CMD:", 4) == 0 || strncasecmp(line, "ALL:", 4) == 0) {
        float v[NUM_MOTORS_CAN + 2] = {0};
        uint8_t n = parseFloatArgs(line + 4, v, NUM_MOTORS_CAN + 2);
        if (n >= _activeMotorCount) {
            if (!validatePoseStrict(v, _activeMotorCount, true)) {
                return;
            }

            bool hasVelOverride = (n >= _activeMotorCount + 1) && (v[_activeMotorCount] > 0.0f);
            bool hasAccOverride = (n >= _activeMotorCount + 2) && (v[_activeMotorCount + 1] >= 0.0f);

            for (uint8_t i = 0; i < _activeMotorCount; i++) {
                if (_states[i].stalled) continue;
                if (_hasRosTarget[i] &&
                    fabsf(v[i] - _lastRosTarget[i]) < 0.05f &&
                    fabsf(_states[i].angleDeg - v[i]) < 0.15f) {
                    continue;
                }

                float vel  = hasVelOverride ? v[_activeMotorCount]     : _defaultSpeedRpm[i];
                float acel = hasAccOverride ? v[_activeMotorCount + 1] : _defaultAccelDegSec2[i];

                applyAbsAngle(_states[i].motorId, v[i], vel, acel);
                _lastRosTarget[i] = v[i];
                _hasRosTarget[i] = true;
            }
        }
        return;
    }

    // 5) Movimiento absoluto simultáneo con (ang, vel, acel) independientes por eje:
    if (strncasecmp(line, "MABS:", 5) == 0) {
        float vals[15] = {0};
        uint8_t n = parseFloatArgs(line + 5, vals, 15);
        uint8_t stride = (n == 15) ? 5 : ((n == _activeMotorCount * 3) ? _activeMotorCount : 0);
        if (stride > 0) {
            if (!validatePoseStrict(vals, _activeMotorCount, true)) {
                return;
            }
            for (uint8_t i = 0; i < _activeMotorCount; i++) {
                applyAbsAngle(_states[i].motorId, vals[i], vals[stride + i], vals[2 * stride + i]);
            }
        }
        return;
    }

    // 6) Movimiento por velocidad simultáneo por eje:
    if (strncasecmp(line, "MVEL:", 5) == 0) {
        float vals[10] = {0};
        uint8_t n = parseFloatArgs(line + 5, vals, 10);
        uint8_t stride = (n == 10) ? 5 : ((n == _activeMotorCount * 2) ? _activeMotorCount : 0);
        if (stride > 0) {
            for (uint8_t i = 0; i < _activeMotorCount; i++) {
                applySpeed(_states[i].motorId, vals[i], vals[stride + i]);
            }
        }
        return;
    }

    // 7) Posiciones de Home: HOMEZERO | HOME | HOME_REST / HOMEREPOSO / REST | SET_REPOSO | SET_HOME | HOME_INFO
    if (strcasecmp(line, "HOME_INFO") == 0) {
        printHomeInfo();
        return;
    }
    if (matchCmdPrefix(line, "HOMEZERO", &args) || matchCmdPrefix(line, "HOME_ZERO", &args)) {
        float v[2] = {0};
        uint8_t n = parseFloatArgs(args, v, 2);
        float vel  = (n >= 1 && v[0] > 0.0f)  ? v[0] : -1.0f;
        float acel = (n >= 2 && v[1] >= 0.0f) ? v[1] : -1.0f;
        goHomeZero(vel, acel);
        return;
    }
    if (matchCmdPrefix(line, "HOME_REST", &args)   ||
        matchCmdPrefix(line, "HOMEREST", &args)    ||
        matchCmdPrefix(line, "HOMEREPOSO", &args)  ||
        matchCmdPrefix(line, "HOME_REPOSO", &args) ||
        matchCmdPrefix(line, "REST", &args)) {
        float v[2] = {0};
        uint8_t n = parseFloatArgs(args, v, 2);
        float vel  = (n >= 1 && v[0] > 0.0f)  ? v[0] : -1.0f;
        float acel = (n >= 2 && v[1] >= 0.0f) ? v[1] : -1.0f;
        goHomeRest(vel, acel);
        return;
    }
    if (matchCmdPrefix(line, "HOME", &args) ||
        matchCmdPrefix(line, "HOME_WORK", &args) ||
        matchCmdPrefix(line, "HOMEWORK", &args)) {
        float v[2] = {0};
        uint8_t n = parseFloatArgs(args, v, 2);
        float vel  = (n >= 1 && v[0] > 0.0f)  ? v[0] : -1.0f;
        float acel = (n >= 2 && v[1] >= 0.0f) ? v[1] : -1.0f;
        goHome(vel, acel);
        return;
    }
    if (matchCmdPrefix(line, "SET_REPOSO", &args)     ||
        matchCmdPrefix(line, "SET_REST", &args)       ||
        matchCmdPrefix(line, "SET_HOME_REST", &args)  ||
        matchCmdPrefix(line, "SET_HOMEREPOSO", &args)) {
        float pose[NUM_MOTORS_CAN] = {0};
        uint8_t n = parseFloatArgs(args, pose, NUM_MOTORS_CAN);
        if (n >= _activeMotorCount) {
            if (setHomeRestPose(pose, n, true)) printHomeInfo();
        } else if (n == 0) {
            if (setCurrentPoseAsHomeRest(true)) printHomeInfo();
        }
        return;
    }
    if (matchCmdPrefix(line, "SET_HOME", &args)) {
        float pose[NUM_MOTORS_CAN] = {0};
        uint8_t n = parseFloatArgs(args, pose, NUM_MOTORS_CAN);
        if (n >= _activeMotorCount) {
            if (setHomePose(pose, n, true)) printHomeInfo();
        } else if (n == 0) {
            if (setCurrentPoseAsHome(true)) printHomeInfo();
        }
        return;
    }

    // 8) Cambiar velocidad por defecto (RPM): DEF_SPD:rpm  o  DEF_SPD:id,rpm
    if (strncasecmp(line, "DEF_SPD:", 8) == 0) {
        float v[2] = {0};
        uint8_t n = parseFloatArgs(line + 8, v, 2);
        if (n == 1 && v[0] > 0.0f) {
            setDefaultSpeedAll(v[0], true);
            printMotionInfo();
        } else if (n >= 2 && v[1] > 0.0f) {
            setDefaultSpeed((uint8_t)lroundf(v[0]), v[1], true);
            printMotionInfo();
        }
        return;
    }

    // 9) Cambiar aceleración por defecto (°/s²): DEF_ACCEL:acel  o  DEF_ACCEL:id,acel
    if (strncasecmp(line, "DEF_ACCEL:", 10) == 0) {
        float v[2] = {0};
        uint8_t n = parseFloatArgs(line + 10, v, 2);
        if (n == 1 && v[0] >= 0.0f) {
            setDefaultAccelerationAll(v[0], true);
            printMotionInfo();
        } else if (n >= 2 && v[1] >= 0.0f) {
            setDefaultAcceleration((uint8_t)lroundf(v[0]), v[1], true);
            printMotionInfo();
        }
        return;
    }

    // 10) Corriente (mA), modo de trabajo (MODE:id,0..5|SR_CLOSE|SR_VFOC), dirección y límites
    if (strncasecmp(line, "CURR:", 5) == 0) {
        float v[2] = {0};
        if (parseFloatArgs(line + 5, v, 2) == 2 && v[0] > 0.0f && v[1] >= 100.0f) {
            setMotorCurrentMA((uint8_t)lroundf(v[0]), (uint16_t)lroundf(v[1]), true);
            printHardwareInfo();
        }
        return;
    }
    if (strncasecmp(line, "MODE:", 5) == 0) {
        const char* p = line + 5;
        while (*p == ' ' || *p == '\t') p++;
        char* endId = nullptr;
        long id = strtol(p, &endId, 10);
        if (endId != p && id > 0) {
            while (*endId == ' ' || *endId == '\t' || *endId == ',') endId++;
            uint8_t mode = 0xFF;
            if (strncasecmp(endId, "SR_CLOSE", 8) == 0 || strncasecmp(endId, "CLOSE", 5) == 0) {
                mode = MKS_MODE_SR_CLOSE;
            } else if (strncasecmp(endId, "SR_VFOC", 7) == 0 || strncasecmp(endId, "VFOC", 4) == 0 || strncasecmp(endId, "FOC", 3) == 0) {
                mode = MKS_MODE_SR_VFOC;
            } else if (strncasecmp(endId, "SR_OPEN", 7) == 0) {
                mode = MKS_MODE_SR_OPEN;
            } else if (strncasecmp(endId, "CR_VFOC", 7) == 0) {
                mode = MKS_MODE_CR_VFOC;
            } else if (strncasecmp(endId, "CR_CLOSE", 8) == 0) {
                mode = MKS_MODE_CR_CLOSE;
            } else if (strncasecmp(endId, "CR_OPEN", 7) == 0) {
                mode = MKS_MODE_CR_OPEN;
            } else {
                char* endMode = nullptr;
                long parsedMode = strtol(endId, &endMode, 10);
                if (endMode != endId && parsedMode >= 0 && parsedMode <= MKS_MODE_SR_VFOC) {
                    mode = (uint8_t)parsedMode;
                }
            }

            if (mode <= MKS_MODE_SR_VFOC) {
                setMotorWorkMode((uint8_t)id, mode, true);
                printHardwareInfo();
            }
        }
        return;
    }
    if (strncasecmp(line, "DIR:", 4) == 0) {
        const char* p = line + 4;
        while (*p == ' ' || *p == '\t') p++;
        char* endId = nullptr;
        long id = strtol(p, &endId, 10);
        if (endId != p && id > 0) {
            while (*endId == ' ' || *endId == '\t' || *endId == ',') endId++;
            uint8_t mode = MKS_DIR_CW;
            if (strncasecmp(endId, "CCW", 3) == 0 || atoi(endId) == 1) {
                mode = MKS_DIR_CCW;
            }
            setMotorDirectionCAN((uint8_t)id, mode);
            printHardwareInfo();
        }
        return;
    }
    if (strncasecmp(line, "LIMITS:", 7) == 0) {
        float v[3] = {0};
        if (parseFloatArgs(line + 7, v, 3) == 3 && v[0] > 0.0f && v[1] < v[2]) {
            setJointLimits((uint8_t)lroundf(v[0]), v[1], v[2], true);
            printLimitsInfo();
        }
        return;
    }
    if (strcasecmp(line, "LIMITS_INFO") == 0) {
        printLimitsInfo();
        return;
    }
    if (strcasecmp(line, "HW_INFO") == 0) {
        printHardwareInfo();
        return;
    }

    // 11) Consultar velocidades y aceleraciones por defecto actuales
    if (strcasecmp(line, "MOTION_INFO") == 0) {
        printMotionInfo();
        return;
    }

    // 12) Parada particular: STOP:id
    if (strncasecmp(line, "STOP:", 5) == 0) {
        int id = atoi(line + 5);
        if (id > 0) applyStop((uint8_t)id);
        return;
    }

    // 13) Parada general: STOP o S
    if (strcasecmp(line, "STOP") == 0 || strcasecmp(line, "S") == 0) {
        applyStopAll();
        if (_commandCallback != nullptr) _commandCallback("STOP_ALL");
        return;
    }

    // 14) Cero de referencia (calibración física 0x92 + NVS): ZERO:id o ZERO
    if (strncasecmp(line, "ZERO:", 5) == 0) {
        int id = atoi(line + 5);
        if (id > 0) setZeroHome((uint8_t)id);
        return;
    }
    if (strcasecmp(line, "ZERO") == 0) {
        setZeroHomeAll();
        return;
    }

    // 15) Vector de offsets angulares y calibración en postura conocida
    if (strncasecmp(line, "OFFSET:", 7) == 0) {
        float v[2] = {0};
        if (parseFloatArgs(line + 7, v, 2) == 2 && v[0] > 0.0f) {
            setAngleOffset((uint8_t)lroundf(v[0]), v[1], true);
        }
        return;
    }
    if (strncasecmp(line, "OFFSETS:", 8) == 0) {
        float offs[NUM_MOTORS_CAN] = {0};
        uint8_t n = parseFloatArgs(line + 8, offs, NUM_MOTORS_CAN);
        if (n >= _activeMotorCount) {
            setAngleOffsets(offs, n, true);
        }
        return;
    }
    if (strncasecmp(line, "CAL_POSE:", 9) == 0) {
        float pose[NUM_MOTORS_CAN] = {0};
        uint8_t n = parseFloatArgs(line + 9, pose, NUM_MOTORS_CAN);
        if (n >= _activeMotorCount) {
            calibrateAtKnownPose(pose, n);
        }
        return;
    }

    // 16) Gestión manual y diagnóstico de NVS
    if (strcasecmp(line, "NVS_SAVE") == 0) {
        saveAllAnglesToNVS();
        return;
    }
    if (strcasecmp(line, "NVS_INFO") == 0) {
        printNVSInfo();
        return;
    }
    if (strncasecmp(line, "AUTO_ALIGN:", 11) == 0) {
        int en = atoi(line + 11);
        setAutoAlignOnBoot(en != 0);
        return;
    }

    // 17) Habilitar / Deshabilitar motor: EN:id,0|1
    if (strncasecmp(line, "EN:", 3) == 0) {
        float v[2] = {0};
        if (parseFloatArgs(line + 3, v, 2) == 2 && v[0] > 0.0f) {
            setMotorEnable((uint8_t)lroundf(v[0]), lroundf(v[1]) != 0);
        }
        return;
    }

    // 18) Desbloqueo de protección stall: UNLOCK:id
    if (strncasecmp(line, "UNLOCK:", 7) == 0) {
        int id = atoi(line + 7);
        if (id > 0) releaseStallProtection((uint8_t)id, false);
        return;
    }

    // 19) Comandos de herramienta -> ControlManager
    if (_commandCallback != nullptr) {
        _commandCallback(line);
    }
}

void CommunicationManager::sendTelemetryToROS() {
    Serial.printf("POS:%.3f,%.3f,%.3f,%.3f,%.3f\n",
                  _states[0].angleDeg,
                  _states[1].angleDeg,
                  _states[2].angleDeg,
                  _states[3].angleDeg,
                  _states[4].angleDeg);

    for (uint8_t i = 0; i < _activeMotorCount; i++) {
        const MKSMotorState& s = _states[i];
        Serial.printf("MKS:%u,%u,%u,%u,%u,%.3f,%.3f,%.1f,%ld\n",
                      s.motorId,
                      s.online ? 1 : 0,
                      s.enabled ? 1 : 0,
                      s.stalled ? 1 : 0,
                      s.motionStatus,
                      s.angleDeg,
                      s.speedRpm,
                      s.estimatedCurrentMa,
                      (long)s.pulses);
    }
}

void CommunicationManager::publishToolTelemetry(uint8_t toolType, int32_t encoderTicks, float currentCommand) {
    Serial.printf("TOOL:%u,%ld,%.2f\n", toolType, (long)encoderTicks, currentCommand);
}