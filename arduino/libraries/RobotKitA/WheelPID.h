#ifndef WHEEL_PID_H
#define WHEEL_PID_H

#include <Arduino.h>
#include "RobotConfig.h"

// Controlador PID independiente por rueda con feedforward lineal,
// anti-windup por saturacion y derivada sobre la medicion.
// Las ganancias se almacenan como miembros para evitar stack-spills en AVR.
class WheelPID {
public:
  WheelPID()
    : _kp(0.0f), _ki(0.0f), _kd(0.0f), _ffMin(0.0f), _ffSlope(0.0f) {
    reset();
  }

  // Reinicia integrador y memoria derivativa antes de una nueva corrida
  void reset() {
    _integral = 0.0f;
    _prevMeas = 0.0f;
    _hasPrev  = false;
  }

  // Carga ganancias PID y coeficientes feedforward desde CalibConfig segun rueda
  void loadGains(const CalibConfig &cfg, bool isRight) {
    if (isRight) {
      _kp      = cfg.kpR;
      _ki      = cfg.kiR;
      _kd      = cfg.kdR;
      _ffMin   = cfg.ffMinR;
      _ffSlope = cfg.ffSlopeR;
    } else {
      _kp      = cfg.kpL;
      _ki      = cfg.kiL;
      _kd      = cfg.kdL;
      _ffMin   = cfg.ffMinL;
      _ffSlope = cfg.ffSlopeL;
    }
  }

  // Calcula PWM [0..255] a 40 Hz: u = sat(f_min + m_ff*v_ref + Kp*e + Ki*I - Kd*dv/dt)
  uint8_t compute(float setpointCmS, float measuredCmS, float dtSec) {
    if (setpointCmS <= 0.05f) {
      reset();
      return 0;
    }
    if (dtSec <= 0.001f) dtSec = 0.025f;

    float err = setpointCmS - measuredCmS;

    // Feedforward lineal: compensa zona muerta de motorreductores amarillos TT
    float ff = _ffMin + _ffSlope * setpointCmS;
    float pTerm = _kp * err;

    // Derivada sobre la medicion para evitar picos al cambiar la consigna
    float dTerm = 0.0f;
    if (_hasPrev) {
      dTerm = -_kd * ((measuredCmS - _prevMeas) / dtSec);
    }
    _prevMeas = measuredCmS;
    _hasPrev  = true;

    // Candidato de integral con cota fisica y anti-windup condicional
    float candIntegral = _integral + err * dtSec;
    if (candIntegral > 40.0f)  candIntegral = 40.0f;
    if (candIntegral < -40.0f) candIntegral = -40.0f;

    float outUnsat = ff + pTerm + (_ki * candIntegral) + dTerm;

    // Solo integra si el actuador no esta saturado en la misma direccion del error
    if ((outUnsat < 255.0f && outUnsat > 0.0f) ||
        (outUnsat >= 255.0f && err < 0.0f) ||
        (outUnsat <= 0.0f && err > 0.0f)) {
      _integral = candIntegral;
    }

    float out = ff + pTerm + (_ki * _integral) + dTerm;
    if (out < 0.0f)   out = 0.0f;
    if (out > 255.0f) out = 255.0f;
    return static_cast<uint8_t>(out + 0.5f); // Redondeo al entero PWM mas cercano
  }

private:
  float _kp;
  float _ki;
  float _kd;
  float _ffMin;
  float _ffSlope;
  float _integral;
  float _prevMeas;
  bool  _hasPrev;
};

#endif // WHEEL_PID_H
