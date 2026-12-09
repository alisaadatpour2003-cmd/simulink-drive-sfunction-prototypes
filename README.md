# Simulink Drive S-Function Prototypes

Two Windows C++ MEX S-functions recovered from the FUM and EPOS4 development folders of the Test Setup workspace. They explore integrating drive commands and feedback directly into Simulink.

| Prototype | Data path |
| --- | --- |
| [FUM torque and telemetry](fum/sf_appl_torque_stream.cpp) | Accepts a torque setpoint, sends APPL serial packets, and exposes status, torque, speed, position and analog input. The block declares a 1 ms sample time. |
| [EPOS4 velocity and feedback](epos4/sf_epos_velocity.cpp) | Uses the maxon EPOS Command Library to open the drive, exercise a fixed velocity command and read measured speed. |

The FUM block requires Windows MATLAB, Simulink and a compatible C++ MEX compiler. To compile without starting a model, run this from `fum`:

~~~matlab
mex sf_appl_torque_stream.cpp APPL.cpp
~~~

The FUM MEX build passed with MATLAB R2025b and Microsoft Visual C++ 2022. The EPOS4 block additionally needs the matching maxon SDK header, import library and runtime DLL from the vendor. Both blocks contain hardware configuration and can send commands when started. The EPOS4 snapshot uses a fixed velocity setpoint even though the block declares an input. These are development prototypes. The separately versioned Test Setup v3 model uses its own drive integration.
