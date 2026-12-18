// =========================================================================
// SystemConfig.cpp (Compatible con ESP32 Arduino Core 3.x - LEDC + TWAI)
// =========================================================================
#include "SystemConfig.h"
#include "driver/gpio.h"
#include <math.h>

// Variables ISR en RAM para encoder de cuadratura del JGY370
static portMUX_TYPE s_encMux = portMUX_INITIALIZER_UNLOCKED;
static volatile int32_t s_gripperEncTicks = 0;
static volatile uint8_t s_encPrevState = 0;
static uint8_t s_encPinA = 255;
static uint8_t s_encPinB = 255;

// Decodificación en cuadratura 4X inmune a rebotes
static void IRAM_ATTR isrGripperEncoder() {
    uint8_t a = (uint8_t)gpio_get_level((gpio_num_t)s_encPinA);
    uint8_t b = (uint8_t)gpio_get_level((gpio_num_t)s_encPinB);
    uint8_t curr = (a << 1) | b;

    static const int8_t quadTable[16] = {
         0, -1,  1,  0,
         1,  0,  0, -1,
        -1,  0,  0,  1,
         0,  1, -1,  0
    };

    portENTER_CRITICAL_ISR(&s_encMux);
    uint8_t prev = s_encPrevState;
    s_gripperEncTicks += quadTable[(prev << 2) | curr];
    s_encPrevState = curr;
    portEXIT_CRITICAL_ISR(&s_encMux);
}

SystemConfig::SystemConfig(byte* i2cPins, byte* CANPins, byte dimCanIds, uint32_t* canIds,
                           byte* pQEncA, byte* pQEncB, byte* pPWMLeft, byte* pPWMRight,
                           byte dimAnalogIn, byte* pAnalogIn, byte dimDigIn, byte* pDigIn,
                           byte dimDigOut, byte* pDigOut) {
    _bauds = 460800;
    timeout = 5000;
    _I2CStatus = false;
    _CANStatus = false;

    _toolBidirectional   = false;
    _toolIndependentDual = false;
    _pwmLeftAttached     = false;
    _pwmRightAttached    = false;
    _pwmLeftInvert       = true;   // Por defecto invertido (optoacoplador 6N137)
    _pwmRightInvert      = true;   // Por defecto invertido (optoacoplador 6N137)
    _pwmLeftResBits      = 10;
    _pwmLeftMaxDuty      = 1023;
    _pwmRightResBits     = 14;
    _pwmRightMaxDuty     = 16383;

    _i2cPins = i2cPins;
    _CANPins = CANPins;

    _dimCanIds = (dimCanIds > 5) ? 5 : dimCanIds;
    for (byte i = 0; i < 5; i++) {
        _canIds[i] = (canIds != nullptr && i < _dimCanIds) ? canIds[i] : 0;
    }

    _pQEncA = pQEncA;
    _pQEncB = pQEncB;
    _pPWMLeft = pPWMLeft;
    _pPWMRight = pPWMRight;
    _dimAnalogIn = dimAnalogIn;
    _pAnalogIn = pAnalogIn;
    _dimDigIn = dimDigIn;
    _pDigIn = pDigIn;
    _dimDigOut = dimDigOut;
    _pDigOut = pDigOut;
}

bool SystemConfig::start() {
    // Asegura inmediatamente estado seguro OFF en pines PWM antes de inicializar otros periféricos
    startToolPWM();

    Serial.begin(_bauds);

    startGPIO();
    startADC();
    startEncoders();
    startCAN();

    return _CANStatus;
}

void SystemConfig::startGPIO() {
    if (_pDigIn != nullptr) {
        for (byte i = 0; i < _dimDigIn; i++) {
            pinMode(_pDigIn[i], INPUT_PULLUP);
        }
    }

    if (_pDigOut != nullptr) {
        for (byte i = 0; i < _dimDigOut; i++) {
            pinMode(_pDigOut[i], OUTPUT);
            digitalWrite(_pDigOut[i], LOW);
        }
    }
}

void SystemConfig::startADC() {
    analogReadResolution(12);
    if (_pAnalogIn != nullptr) {
        for (byte i = 0; i < _dimAnalogIn; i++) {
            pinMode(_pAnalogIn[i], INPUT);
            analogSetPinAttenuation(_pAnalogIn[i], ADC_11db);
        }
    }
}

void SystemConfig::startEncoders() {
    if (_pQEncA != nullptr && _pQEncB != nullptr) {
        s_encPinA = _pQEncA[0];
        s_encPinB = _pQEncB[0];
        pinMode(s_encPinA, INPUT_PULLUP);
        pinMode(s_encPinB, INPUT_PULLUP);

        s_encPrevState = ((uint8_t)digitalRead(s_encPinA) << 1) | (uint8_t)digitalRead(s_encPinB);
        attachInterrupt(digitalPinToInterrupt(s_encPinA), isrGripperEncoder, CHANGE);
        attachInterrupt(digitalPinToInterrupt(s_encPinB), isrGripperEncoder, CHANGE);
    }
}

void SystemConfig::startCAN() {
    if (_CANPins == nullptr || _dimCanIds == 0) {
        _CANStatus = false;
        return;
    }

    // _CANPins[0] = TX, _CANPins[1] = RX
    twai_general_config_t cfg_general = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)_CANPins[0],
        (gpio_num_t)_CANPins[1],
        TWAI_MODE_NORMAL
    );
    cfg_general.rx_queue_len = 64;
    cfg_general.tx_queue_len = 32;

    twai_timing_config_t cfg_tiempos = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t cfg_filtros = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&cfg_general, &cfg_tiempos, &cfg_filtros) == ESP_OK) {
        if (twai_start() == ESP_OK) {
            _CANStatus = true;
            return;
        }
    }

    _CANStatus = false;
}

void SystemConfig::maintainCANBus() {
    if (!_CANStatus) return;

    twai_status_info_t status;
    if (twai_get_status_info(&status) != ESP_OK) return;

    if (status.state == TWAI_STATE_BUS_OFF) {
        twai_initiate_recovery();
    } else if (status.state == TWAI_STATE_STOPPED) {
        twai_start();
    }
}

void SystemConfig::setToolPWMInversion(bool invertLeft, bool invertRight) {
    _pwmLeftInvert  = invertLeft;
    _pwmRightInvert = invertRight;

    // Si el pin derecho está como salida digital estática (modo no dual y no bidireccional), actualizar su nivel seguro
    if (_pPWMRight != nullptr && !_pwmRightAttached && !_toolBidirectional && !_toolIndependentDual) {
        pinMode(_pPWMRight[0], OUTPUT);
        digitalWrite(_pPWMRight[0], _pwmRightInvert ? HIGH : LOW);
    }
}

void SystemConfig::detachToolPWM() {
    if (_pwmLeftAttached && _pPWMLeft != nullptr) {
        ledcDetach(_pPWMLeft[0]);
        _pwmLeftAttached = false;
    }
    if (_pwmRightAttached && _pPWMRight != nullptr) {
        ledcDetach(_pPWMRight[0]);
        _pwmRightAttached = false;
    }
}

void SystemConfig::startToolPWM() {
    // Arranque seguro en modo dual independiente: Pin 12 (20 kHz bomba) + Pin 13 (50 Hz servo), ambos en 0% lógico
    configureIndependentToolPWM(20000, 50);
}

void SystemConfig::configureIndependentToolPWM(uint32_t leftFreqHz, uint32_t rightFreqHz) {
    detachToolPWM();

    _toolBidirectional   = false;
    _toolIndependentDual = true;

    if (_pPWMLeft != nullptr) {
        pinMode(_pPWMLeft[0], OUTPUT);
        digitalWrite(_pPWMLeft[0], _pwmLeftInvert ? HIGH : LOW);

        _pwmLeftResBits = (leftFreqHz <= 100) ? 14 : 10;
        _pwmLeftMaxDuty = (1UL << _pwmLeftResBits) - 1UL;

        _pwmLeftAttached = ledcAttach(_pPWMLeft[0], leftFreqHz, _pwmLeftResBits);
        if (_pwmLeftAttached) {
            setPWMLeftDuty(0.0f);
        }
    }

    if (_pPWMRight != nullptr) {
        pinMode(_pPWMRight[0], OUTPUT);
        digitalWrite(_pPWMRight[0], _pwmRightInvert ? HIGH : LOW);

        _pwmRightResBits = (rightFreqHz <= 100) ? 14 : 10;
        _pwmRightMaxDuty = (1UL << _pwmRightResBits) - 1UL;

        _pwmRightAttached = ledcAttach(_pPWMRight[0], rightFreqHz, _pwmRightResBits);
        if (_pwmRightAttached) {
            setPWMRightDuty(0.0f);
        }
    }
}

void SystemConfig::configureToolPWM(uint32_t freqHz, bool bidirectionalHBridge) {
    if (_pPWMLeft == nullptr) return;

    detachToolPWM();

    _toolBidirectional   = bidirectionalHBridge;
    _toolIndependentDual = false;

    uint8_t resBits = (freqHz <= 100) ? 14 : 10;
    uint32_t maxDuty = (1UL << resBits) - 1UL;

    _pwmLeftResBits  = resBits;
    _pwmLeftMaxDuty  = maxDuty;
    _pwmRightResBits = resBits;
    _pwmRightMaxDuty = maxDuty;

    pinMode(_pPWMLeft[0], OUTPUT);
    digitalWrite(_pPWMLeft[0], _pwmLeftInvert ? HIGH : LOW);

    _pwmLeftAttached = ledcAttach(_pPWMLeft[0], freqHz, _pwmLeftResBits);
    if (_pwmLeftAttached) {
        setPWMLeftDuty(0.0f);
    }

    if (_pPWMRight != nullptr) {
        pinMode(_pPWMRight[0], OUTPUT);
        digitalWrite(_pPWMRight[0], _pwmRightInvert ? HIGH : LOW);

        if (_toolBidirectional) {
            _pwmRightAttached = ledcAttach(_pPWMRight[0], freqHz, _pwmRightResBits);
            if (_pwmRightAttached) {
                setPWMRightDuty(0.0f);
            }
        }
    }
}

void SystemConfig::setPWMLeftDuty(float dutyPercent) {
    if (_pPWMLeft == nullptr || !_pwmLeftAttached) return;

    float d = constrain(dutyPercent, 0.0f, 100.0f);
    uint32_t rawTicks = (uint32_t)lroundf((d / 100.0f) * (float)_pwmLeftMaxDuty);
    uint32_t outTicks = _pwmLeftInvert ? (_pwmLeftMaxDuty - rawTicks) : rawTicks;
    ledcWrite(_pPWMLeft[0], outTicks);
}

void SystemConfig::setPWMRightDuty(float dutyPercent) {
    if (_pPWMRight == nullptr || !_pwmRightAttached) return;

    float d = constrain(dutyPercent, 0.0f, 100.0f);
    uint32_t rawTicks = (uint32_t)lroundf((d / 100.0f) * (float)_pwmRightMaxDuty);
    uint32_t outTicks = _pwmRightInvert ? (_pwmRightMaxDuty - rawTicks) : rawTicks;
    ledcWrite(_pPWMRight[0], outTicks);
}

void SystemConfig::setToolPWMDuty(float dutyLeftPercent, float dutyRightPercent) {
    setPWMLeftDuty(dutyLeftPercent);

    if (_pPWMRight != nullptr && (_toolBidirectional || _toolIndependentDual) && _pwmRightAttached) {
        setPWMRightDuty(dutyRightPercent);
    }
}

int32_t SystemConfig::getGripperEncoderTicks() const {
    portENTER_CRITICAL(&s_encMux);
    int32_t ticks = s_gripperEncTicks;
    portEXIT_CRITICAL(&s_encMux);
    return ticks;
}

void SystemConfig::resetGripperEncoder() {
    portENTER_CRITICAL(&s_encMux);
    s_gripperEncTicks = 0;
    portEXIT_CRITICAL(&s_encMux);
}

void SystemConfig::setDigitalOut(byte index, bool state) {
    if (_pDigOut != nullptr && index < _dimDigOut) {
        digitalWrite(_pDigOut[index], state ? HIGH : LOW);
    }
}

bool SystemConfig::readDigitalIn(byte index) const {
    if (_pDigIn != nullptr && index < _dimDigIn) {
        return (digitalRead(_pDigIn[index]) == HIGH);
    }
    return false;
}

float SystemConfig::readAnalogVolts(byte channel) const {
    if (_pAnalogIn == nullptr || channel >= _dimAnalogIn) return 0.0f;
    uint32_t mv = analogReadMilliVolts(_pAnalogIn[channel]);
    return (float)mv / 1000.0f;
}
