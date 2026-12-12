
# Active Suspension Control for a Quarter-Car Model

## Project Overview

This project develops and simulates a two-degree-of-freedom (2-DOF)
quarter-car suspension model using MATLAB and Simulink.

The main objective is to compare passive and active suspension
systems and investigate the effects of different control
strategies on vehicle ride comfort and road holding.

## Suspension Configurations

Three configurations are investigated:

1. **Passive Suspension**
   - Conventional suspension spring and damper.
   - No actuator force.

2. **PID Active Suspension**
   - Velocity-feedback control.
   - PID controller calculates the actuator force.

3. **LQR Active Suspension**
   - Four-state feedback control.
   - Optimal state-feedback gain calculated using MATLAB.

## System Parameters

| Parameter | Value |
|---|---:|
| Sprung Mass | 300 kg |
| Unsprung Mass | 40 kg |
| Suspension Stiffness | 16000 N/m |
| Suspension Damping | 1000 Ns/m |
| Tire Stiffness | 190000 N/m |
| Actuator Force Limit | ±3000 N |
| Road Bump Height | 0.05 m |
| Simulation Duration | 5 seconds |

## Software and Tools

- MATLAB
- Simulink
- Control System Toolbox
- PID Control
- Linear Quadratic Regulator (LQR)

## Performance Evaluation

The suspension systems are evaluated using:

- Sprung mass acceleration.
- Body displacement.
- Suspension deflection.
- Dynamic tire force.
- Actuator force.
- RMS performance indicators.

## Project Structure

- `01_MATLAB_Setup`: MATLAB scripts and controller design.
- `02_Simulink_Models`: Simulink model.
- `03_Simulation_Results`: Passive, PID and LQR results.
- `04_Figures`: Simulation plots and comparison charts.
- `05_Report_and_Presentation`: Research report and presentation.

## How to Run

1. Open MATLAB.
2. Set the project folder as the Current Folder.
3. Run `Run_All_Simulations.m`.
4. Review the generated simulation results and figures.

## Project Objective

To investigate the trade-offs between ride comfort,
road holding, suspension travel, and actuator effort
using different suspension control strategies.

## Author

Student Name: Omar Sherif

Project Type: Individual Simulation-Based Research Project
