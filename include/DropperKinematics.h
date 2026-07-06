/**
 * @file DropperKinematics.h
 * @brief Simple kinematic helpers for the Dropper guidance & control stack.
 *
 * Small, deterministic helper functions for mapping high-level control
 * commands to low-level actuator commands and for simple thrust/duty-cycle
 * conversions. Implementation must remain allocation-free and real-time safe.
 */
#pragma once
// #include <ArduinoEigen.h>

// #include "Structs/include/ActuatorCMD.h"
// #include "Structs/include/ControlCMD.h"

// // TODO: Sense Battery Voltage from Voltage Divider
// double BatteryVoltageVolts = 12.2;

// /**
//  * @brief Convert required thrust (Newtons) into an estimated PWM duty cycle percent.
//  *
//  * This is a simple linear mapping used as a placeholder. Units:
//  *  - thrustNewtons : Newtons (N)
//  *  - return value   : duty cycle percent (0.0 - 100.0)
//  *
//  * @param thrustNewtons Required thrust in Newtons.
//  * @return double Estimated duty-cycle percentage.
//  */
// inline double thrustToDutyCycle(double thrustNewtons) {
//     double requiredDutyCycle = (100.0 / 155.0) * (thrustNewtons / BatteryVoltageVolts);
//     return requiredDutyCycle;
// }

// /**
//  * @brief Translate a high-level ControlCMD into low-level ActuatorCMD.
//  *
//  * This function performs the vehicle-specific kinematic mixing from control
//  * moments / thrust to actuator setpoints. Currently a stub and must be
//  * implemented with actuator limits, mixing matrix and safety checks.
//  *
//  * @param cmd High-level control command (moments, thrust).
//  * @return ActuatorCMD Low-level actuator command structure.
//  */
// inline ActuatorCMD controlToActuator(const ControlCMD &cmd) {
//     ActuatorCMD actuatorCmd;

//     // TODO: implement kinematics (mixing, limits, scaling)
//     (void)cmd; // silence unused param until implemented

//     return actuatorCmd;
// }