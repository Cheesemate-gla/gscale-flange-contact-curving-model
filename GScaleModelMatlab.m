%% Introduction

% All values required by the original G-scale train model are defined here.
% Keeping these values in one script makes the model easier to check and run.
% The motor values are set first, followed by the train starting positions.

clc
%% DC Motor Parameters

% The motor current and torque must be calculated before the driving force.
% Therefore, the electrical motor values are set first.

Rm = 2.1; % Motor Resistance
L = 0.001; % Motor Inductance
Ke = 0.01275; % Back-EMF constant in V s/rad.
Kt = 0.01275; % Torque Constant

% The total motor output depends on the number of motors.
% The force at each wheel also depends on the number of wheels.
% Therefore, both values are set before the drivetrain calculation.

num_motors = 2;
num_wheels = 8;

% Set the mechanical values used to convert motor torque into wheel force.

eff = 0.85; % Drivetrain Efficiency
r = 0.017; % Wheel Radius
G = 30; % Gear Ratio

Vtrack = 20; % Track supply voltage in volts.

%% Train Parameters

% The locomotive position is used as the starting reference.

x01 = 0; % Locomotive

% The three wagons start behind the locomotive.

x02 = -0.5225; % Wagon 1
x03 = -1.1225; % Wagon 2
x04 = -1.7225; % Wagon 3