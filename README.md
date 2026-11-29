# foc_driver

FOC driver for one brushless motor, made for quasi-direct-drive joints in legged robots. Own PCB (KiCad) and firmware written from scratch.

> **Work in progress.** Rev 0.1 board, still being tested.

![FOC driver rev 0.1](images/board.jpg)

## How it works

Every 20 kHz cycle the firmware measures the three phase currents and the rotor angle (magnetic encoder), turns them into torque current **i_q** and field current **i_d**, and two PI controllers keep i_d = 0 and i_q at the target. The PI gains are set from the measured motor R and L (1 kHz bandwidth).

On top of the current loop runs the impedance (MIT) controller, used in legged robots:

```
τ = K_p·(θ_ref − θ) + K_d·(ω_ref − ω) + τ_ff        i_q = τ / K_t
```

The joint acts like a spring with a damper. Position and velocity modes are special cases (ω_ref = 0 or K_p = 0).

Calibration (pole pairs, direction, angle offset, encoder error) runs automatically and is saved in flash. Protection: overcurrent, voltage, temperature, I²t and watchdog. The bridge turns on only on command.

## Hardware

STM32G431 · DRV8323RS gate driver · 3× 1 mΩ shunts · MT6701 encoder · CAN FD · 6S LiPo · motor Eaglepower LA8308 + 6:1 gearbox

## Status

- Working: current, velocity, position and impedance control, calibration, protection
- Next: CAN protocol, more drives on one bus, higher currents
