// =========================================================================
// SystemConfig.h (Compatible con ESP32 Arduino Core 3.x - LEDC + TWAI)
// =========================================================================
#pragma once

#include <Arduino.h>
#include "driver/twai.h"

class SystemConfig {
public:
    SystemConfig(byte* i2cPins, byte* CANPins, byte dimCanIds, uint32_t* canIds,
                 byte* pQEncA, byte* pQEncB, byte* pPWMLeft, byte* pPWMRight,
                 byte dimAnalogIn, byte* pAnalogIn, byte dimDigIn, byte* pDigIn,
                 byte dimDigOut, byte* pDigOut);

    bool start();

    // Configura lógica invertida independiente por pin (true = salida invertida por optoacoplador 6N137)
    // Llamar antes de start() para evitar pulsos indeseados durante el arranque.
    void setToolPWMInversion(bool invertLeft, bool invertRight);
    bool isPWMLeftInverted() const { return _pwmLeftInvert; }
    bool isPWMRightInverted() const { return _pwmRightInvert; }

    // Modo dual independiente (uso simultáneo):
    // - Left  (pin 12): Bomba de vacío (ej. 20000 Hz, 10-bit)
    // - Right (pin 13): Servo MG996R   (ej.    50 Hz, 14-bit)
    void configureIndependentToolPWM(uint32_t leftFreqHz, uint32_t rightFreqHz);

    // Modo clásico compartido o puente H bidireccional (JGY370: 20000 Hz, 2 canales)
    void configureToolPWM(uint32_t freqHz, bool bidirectionalHBridge);

    // Control independiente de ciclo útil (0.0 .. 100.0 % lógico; la inversión se aplica aquí)
    void setPWMLeftDuty(float dutyPercent);
    void setPWMRightDuty(float dutyPercent);
    void setToolPWMDuty(float dutyLeftPercent, float dutyRightPercent);

    // Supervisión no bloqueante del controlador CAN (recupera BUS_OFF -> STOPPED -> RUNNING)
    void maintainCANBus();

    // Lectura del encoder de cuadratura de la herramienta (JGY370)
    int32_t getGripperEncoderTicks() const;
    void resetGripperEncoder();

    // Utilidades GPIO / ADC
    void setDigitalOut(byte index, bool state);
    bool readDigitalIn(byte index) const;
    float readAnalogVolts(byte channel) const;

    // Getters de configuración
    bool isCANReady() const { return _CANStatus; }
    byte getNumCanIds() const { return _dimCanIds; }
    uint32_t getCanId(byte index) const { return (index < _dimCanIds) ? _canIds[index] : 0; }
    uint32_t getBaudRate() const { return _bauds; }

private:
    void startGPIO();
    void startADC();
    void startEncoders();
    void startCAN();
    void startToolPWM();
    void detachToolPWM();

    uint32_t _bauds;
    uint32_t timeout;
    bool _I2CStatus;
    bool _CANStatus;

    byte* _i2cPins;
    byte* _CANPins;
    byte _dimCanIds;
    uint32_t _canIds[5];

    byte* _pQEncA;
    byte* _pQEncB;
    byte* _pPWMLeft;
    byte* _pPWMRight;

    byte _dimAnalogIn;
    byte* _pAnalogIn;
    byte _dimDigIn;
    byte* _pDigIn;
    byte _dimDigOut;
    byte* _pDigOut;

    bool     _toolBidirectional;
    bool     _toolIndependentDual;
    bool     _pwmLeftAttached;
    bool     _pwmRightAttached;
    bool     _pwmLeftInvert;
    bool     _pwmRightInvert;
    uint8_t  _pwmLeftResBits;
    uint32_t _pwmLeftMaxDuty;
    uint8_t  _pwmRightResBits;
    uint32_t _pwmRightMaxDuty;
};
