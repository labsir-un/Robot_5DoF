// =========================================================================
// ControlManager.cpp
// =========================================================================
#include "ControlManager.h"
#include <math.h>
#include <stdio.h>
#include <strings.h>
#include <stdlib.h>

// Puntero estático ligero para enlazar el callback de CommunicationManager sin std::function
static ControlManager* s_activeControlInstance = nullptr;

static void forwardExternalCommand(const char* cmdLine) {
    if (s_activeControlInstance != nullptr) {
        s_activeControlInstance->handleExternalCommand(cmdLine);
    }
}

static const char* toolTypeToStr(ToolType t) {
    switch (t) {
        case ToolType::VACUUM_PUMP:    return "VACUUM_PUMP";
        case ToolType::SERVO_6V:       return "SERVO_6V";
        case ToolType::JGY370_ENCODER: return "JGY370_ENCODER";
        default:                       return "UNKNOWN";
    }
}

ControlManager::ControlManager(SystemConfig& sysConfig, CommunicationManager& commManager, const ControlInitParams& params)
    : _sysConfig(sysConfig),
      _commManager(commManager),
      _params(params),
      _toolTargetValue(0.0f),
      _vacuumDutyPercent(0.0f),
      _servoAngleDeg(constrain(params.servoInitDeg, 0.0f, 180.0f)),
      _servoEnabled(false),
      _hwInHBridgeMode(false),
      _jgyClosedLoopActive(false),
      _prevEncTicks(0),
      _lastControlMicros(0),
      _lastToolTelemMillis(0) {
    s_activeControlInstance = this;
}

void ControlManager::begin() {
    _commManager.setCommandCallback(forwardExternalCommand);
    _sysConfig.setToolPWMInversion(_params.invertVacuumPWM, _params.invertServoPWM);

    if (_params.activeTool == ToolType::JGY370_ENCODER) {
        _sysConfig.configureToolPWM(20000, true); // 20 kHz puente H bidireccional (pines 12 y 13)
        _hwInHBridgeMode = true;
        _sysConfig.resetGripperEncoder();
        _prevEncTicks = 0;
        _jgyClosedLoopActive = false;
        _toolTargetValue = 0.0f;
        _sysConfig.setToolPWMDuty(0.0f, 0.0f);
    } else {
        // Modo dual independiente: Pin 12 = Bomba vacío (20 kHz), Pin 13 = Servo MG996R (50 Hz)
        _sysConfig.configureIndependentToolPWM(20000, 50);
        _hwInHBridgeMode = false;
        _vacuumDutyPercent = 0.0f;
        _servoEnabled = false;
        _sysConfig.setPWMLeftDuty(0.0f);
        _sysConfig.setPWMRightDuty(0.0f);

        if (_params.activeTool == ToolType::SERVO_6V) {
            applyServo6V(_servoAngleDeg);
        } else {
            _toolTargetValue = 0.0f;
        }
    }

    _lastControlMicros = micros();
    _lastToolTelemMillis = millis();
}

void ControlManager::update() {
    uint32_t nowMicros = micros();

    // Lazo de control de herramienta cada 5 ms (200 Hz)
    if (nowMicros - _lastControlMicros >= 5000) {
        _lastControlMicros = nowMicros;

        if (_params.activeTool == ToolType::JGY370_ENCODER && _jgyClosedLoopActive) {
            updateJGY370ClosedLoop();
        }
    }

    // Envío de telemetría de herramienta hacia ROS a 50 Hz
    uint32_t nowMillis = millis();
    if (nowMillis - _lastToolTelemMillis >= 20) {
        _lastToolTelemMillis = nowMillis;
        _commManager.publishToolTelemetry(
            (uint8_t)_params.activeTool,
            _sysConfig.getGripperEncoderTicks(),
            _toolTargetValue
        );
    }
}

// =========================================================================
// MOVIMIENTOS Y PARADAS DE MOTORES CAN
// =========================================================================
bool ControlManager::moveMotorAbs(uint8_t motorId, float angleDeg, float speedRpm, float accelDegSec2) {
    return _commManager.applyAbsAngle(motorId, angleDeg, speedRpm, accelDegSec2);
}

bool ControlManager::moveMotorRel(uint8_t motorId, float deltaAngleDeg, float speedRpm, float accelDegSec2) {
    return _commManager.applyRelAngle(motorId, deltaAngleDeg, speedRpm, accelDegSec2);
}

bool ControlManager::moveMotorSpeed(uint8_t motorId, float speedRpm, float accelDegSec2) {
    return _commManager.applySpeed(motorId, speedRpm, accelDegSec2);
}

bool ControlManager::stopMotor(uint8_t motorId) {
    return _commManager.applyStop(motorId);
}

void ControlManager::stopAll() {
    _commManager.applyStopAll();
    stopTool();
}

// =========================================================================
// CAMBIO DE HERRAMIENTA Y ACTUACIÓN SIMULTÁNEA (PIN 12 BOMBA / PIN 13 SERVO)
// =========================================================================
void ControlManager::setActiveTool(ToolType newTool) {
    if (newTool == ToolType::JGY370_ENCODER) {
        if (!_hwInHBridgeMode) {
            _vacuumDutyPercent = 0.0f;
            _servoEnabled = false;
            _sysConfig.configureToolPWM(20000, true);
            _hwInHBridgeMode = true;
        }
        _params.activeTool = ToolType::JGY370_ENCODER;
        _sysConfig.resetGripperEncoder();
        _prevEncTicks = 0;
        _jgyClosedLoopActive = false;
        _toolTargetValue = 0.0f;
        _sysConfig.setToolPWMDuty(0.0f, 0.0f);
        return;
    }

    // Si veníamos de puente H (JGY370), volver a modo dual independiente (20 kHz / 50 Hz)
    if (_hwInHBridgeMode) {
        _jgyClosedLoopActive = false;
        _sysConfig.configureIndependentToolPWM(20000, 50);
        _hwInHBridgeMode = false;
        _vacuumDutyPercent = 0.0f;
        _servoEnabled = false;
        _sysConfig.setPWMLeftDuty(0.0f);
        _sysConfig.setPWMRightDuty(0.0f);
    }

    // Cambiar entre VACUUM_PUMP y SERVO_6V mantiene ambos canales activos sin interrupción
    _params.activeTool = newTool;
    _toolTargetValue = (newTool == ToolType::VACUUM_PUMP) ? _vacuumDutyPercent : _servoAngleDeg;
}

void ControlManager::setToolCommand(float value) {
    switch (_params.activeTool) {
        case ToolType::VACUUM_PUMP:
            applyVacuumPump(value);
            break;

        case ToolType::SERVO_6V:
            applyServo6V(value);
            break;

        case ToolType::JGY370_ENCODER:
            _toolTargetValue = value;
            _jgyClosedLoopActive = true;
            break;
    }
}

void ControlManager::setVacuumPump(float percent) {
    if (_hwInHBridgeMode) {
        Serial.println("ERR:TOOL_CONFLICT,JGY370_ACTIVE");
        return;
    }
    applyVacuumPump(percent);
}

void ControlManager::setServoAngle(float angleDeg) {
    if (_hwInHBridgeMode) {
        Serial.println("ERR:TOOL_CONFLICT,JGY370_ACTIVE");
        return;
    }
    applyServo6V(angleDeg);
}

void ControlManager::disableServo() {
    if (_hwInHBridgeMode) return;
    _servoEnabled = false;
    _sysConfig.setPWMRightDuty(0.0f); // 0% lógico -> pin 13 HIGH (si invertido) -> 0V tras 6N137
}

void ControlManager::setToolPWMInversion(bool invertVac, bool invertServo) {
    _params.invertVacuumPWM = invertVac;
    _params.invertServoPWM  = invertServo;
    _sysConfig.setToolPWMInversion(invertVac, invertServo);

    // Reaplica salidas inmediatas con la nueva polaridad
    if (_hwInHBridgeMode) {
        _jgyClosedLoopActive = false;
        _sysConfig.setToolPWMDuty(0.0f, 0.0f);
    } else {
        applyVacuumPump(_vacuumDutyPercent);
        if (_servoEnabled) {
            applyServo6V(_servoAngleDeg);
        } else {
            _sysConfig.setPWMRightDuty(0.0f);
        }
    }
}

void ControlManager::printToolInfo() {
    Serial.printf("TOOL_CFG:active=%u(%s),vac=%.1f%%,servo=%.1fdeg(en=%u),inv_vac=%u,inv_servo=%u\n",
                  (uint8_t)_params.activeTool,
                  toolTypeToStr(_params.activeTool),
                  _vacuumDutyPercent,
                  _servoAngleDeg,
                  _servoEnabled ? 1 : 0,
                  _params.invertVacuumPWM ? 1 : 0,
                  _params.invertServoPWM ? 1 : 0);
}

void ControlManager::setJGY370OpenLoopSpeed(float dutySignedPercent) {
    if (_params.activeTool != ToolType::JGY370_ENCODER || !_hwInHBridgeMode) return;

    _jgyClosedLoopActive = false;
    float d = constrain(dutySignedPercent, -_params.jgyMaxDuty, _params.jgyMaxDuty);

    if (d > 0.5f) {
        _sysConfig.setToolPWMDuty(d, 0.0f);
    } else if (d < -0.5f) {
        _sysConfig.setToolPWMDuty(0.0f, -d);
    } else {
        _sysConfig.setToolPWMDuty(0.0f, 0.0f);
    }
}

void ControlManager::stopTool() {
    _jgyClosedLoopActive = false;

    if (_hwInHBridgeMode) {
        _toolTargetValue = 0.0f;
        _sysConfig.setToolPWMDuty(0.0f, 0.0f);
    } else {
        // Apaga siempre la bomba de vacío; el servo mantiene su posición (usa SERVO_OFF para soltarlo)
        applyVacuumPump(0.0f);
    }
}

void ControlManager::zeroToolEncoder() {
    _sysConfig.resetGripperEncoder();
    _prevEncTicks = 0;
    if (_params.activeTool == ToolType::JGY370_ENCODER) {
        _toolTargetValue = 0.0f;
    }
}

void ControlManager::applyVacuumPump(float percent) {
    float duty = constrain(percent, 0.0f, 100.0f);
    _vacuumDutyPercent = duty;
    if (_params.activeTool == ToolType::VACUUM_PUMP) {
        _toolTargetValue = duty;
    }
    _sysConfig.setPWMLeftDuty(duty); // Pin 12 (20 kHz)
}

void ControlManager::applyServo6V(float angleDeg) {
    float clampedDeg = constrain(angleDeg, 0.0f, 180.0f);
    _servoAngleDeg = clampedDeg;
    _servoEnabled = true;
    if (_params.activeTool == ToolType::SERVO_6V) {
        _toolTargetValue = clampedDeg;
    }

    // Periodo a 50 Hz = 20,000 us -> duty lógico (%) = (pulseUs / 20000.0) * 100.0
    // Si invertServoPWM == true, SystemConfig escribe (100 - duty) en el GPIO para compensar el 6N137
    float pulseUs = _params.servoMinUs + (clampedDeg / 180.0f) * (_params.servoMaxUs - _params.servoMinUs);
    float dutyPercent = (pulseUs / 20000.0f) * 100.0f;
    _sysConfig.setPWMRightDuty(dutyPercent); // Pin 13 (50 Hz)
}

void ControlManager::updateJGY370ClosedLoop() {
    int32_t currentTicks = _sysConfig.getGripperEncoderTicks();
    int32_t targetTicks  = (int32_t)lroundf(_toolTargetValue);
    int32_t error        = targetTicks - currentTicks;

    if (abs(error) <= _params.jgyDeadbandTicks) {
        _sysConfig.setToolPWMDuty(0.0f, 0.0f);
        _prevEncTicks = currentTicks;
        return;
    }

    int32_t dTicks = currentTicks - _prevEncTicks;
    _prevEncTicks = currentTicks;

    float control = (_params.jgyKp * (float)error) - (_params.jgyKd * (float)dTicks);
    float duty = constrain(control, -_params.jgyMaxDuty, _params.jgyMaxDuty);

    if (duty > 0.0f) {
        _sysConfig.setToolPWMDuty(duty, 0.0f);
    } else {
        _sysConfig.setToolPWMDuty(0.0f, -duty);
    }
}

void ControlManager::handleExternalCommand(const char* cmdLine) {
    if (strcasecmp(cmdLine, "STOP_ALL") == 0) {
        stopTool();
        return;
    }

    // TOOL_INFO -> consulta herramienta activa, bomba, servo e inversión
    if (strcasecmp(cmdLine, "TOOL_INFO") == 0) {
        printToolInfo();
        return;
    }

    // TOOL_TYPE:<0|1|2|VAC|SERVO|JGY> -> cambia la herramienta activa para TOOL:
    if (strncasecmp(cmdLine, "TOOL_TYPE:", 10) == 0) {
        const char* arg = cmdLine + 10;
        while (*arg == ' ' || *arg == '\t') arg++;

        if (strncasecmp(arg, "VAC", 3) == 0 || atoi(arg) == 0 && (*arg == '0' || *arg == 'V' || *arg == 'v')) {
            setActiveTool(ToolType::VACUUM_PUMP);
            printToolInfo();
        } else if (strncasecmp(arg, "SERVO", 5) == 0 || atoi(arg) == 1) {
            setActiveTool(ToolType::SERVO_6V);
            printToolInfo();
        } else if (strncasecmp(arg, "JGY", 3) == 0 || atoi(arg) == 2) {
            setActiveTool(ToolType::JGY370_ENCODER);
            printToolInfo();
        }
        return;
    }

    // TOOL_INV:<inv_vac_0|1>,<inv_servo_0|1> -> ajusta inversión del optoacoplador en caliente
    if (strncasecmp(cmdLine, "TOOL_INV:", 9) == 0) {
        int invVac = 1;
        int invServo = 1;
        int parsed = sscanf(cmdLine + 9, "%d,%d", &invVac, &invServo);
        if (parsed == 1) {
            setToolPWMInversion(invVac != 0, invVac != 0);
            printToolInfo();
        } else if (parsed == 2) {
            setToolPWMInversion(invVac != 0, invServo != 0);
            printToolInfo();
        }
        return;
    }

    // VAC:<0..100> o VACUUM:<0..100> -> control directo bomba en pin 12
    if (strncasecmp(cmdLine, "VAC:", 4) == 0) {
        setVacuumPump((float)atof(cmdLine + 4));
        return;
    }
    if (strncasecmp(cmdLine, "VACUUM:", 7) == 0) {
        setVacuumPump((float)atof(cmdLine + 7));
        return;
    }

    // SERVO:<0..180> -> control directo MG996R en pin 13
    if (strncasecmp(cmdLine, "SERVO:", 6) == 0) {
        setServoAngle((float)atof(cmdLine + 6));
        return;
    }

    // SERVO_OFF -> detiene pulsos del MG996R (salida 0V tras 6N137)
    if (strcasecmp(cmdLine, "SERVO_OFF") == 0) {
        disableServo();
        return;
    }

    // TOOL:<valor> -> % bomba (0..100), grados servo (0..180) o ticks objetivo JGY370 según activeTool
    if (strncasecmp(cmdLine, "TOOL:", 5) == 0) {
        float val = (float)atof(cmdLine + 5);
        setToolCommand(val);
        return;
    }

    // TOOL_SPD:<duty> -> velocidad lazo abierto JGY370 (-100..100%)
    if (strncasecmp(cmdLine, "TOOL_SPD:", 9) == 0) {
        float duty = (float)atof(cmdLine + 9);
        setJGY370OpenLoopSpeed(duty);
        return;
    }

    // TOOL_ZERO -> reinicia ticks del encoder de cuadratura
    if (strcasecmp(cmdLine, "TOOL_ZERO") == 0) {
        zeroToolEncoder();
        return;
    }
}
