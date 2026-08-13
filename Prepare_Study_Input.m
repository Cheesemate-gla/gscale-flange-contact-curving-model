%% Prepare the motor-force input for the wheelset studies

% This script runs the original train model and gets the motor force.
% The motor force is then prepared for the wheelset studies.

clc

%% Find the model folder
projectDir = fileparts(mfilename('fullpath'));
cd(projectDir)

%% Run the original longitudinal model
run('GScaleModelMatlab.m')

baseModelResult = sim('GScaleModelSimulink');
FMotor_out = baseModelResult.FMotor_out;

clear baseModelResult
disp('We did it! Motor force ready. Run Flange_Contact.m or Radius_Study.m.')

%% Plot the motor-force input

% Read the time values from the motor-force timeseries.
% (:) changes the time values into one column.
t = FMotor_out.Time(:);

% Read the motor-force data from the timeseries.
% squeeze removes dimensions of length one.
F = squeeze(FMotor_out.Data);
use = t <= 14;

figure
plot(t(use),F(use),'LineWidth',1.3)
hold on
plot(t(use),F(use)/4,'LineWidth',1.3)

grid on
xlim([0 14])
ylim([0 25])
xlabel('Time (s)')
ylabel('Motor force (N)')
title('Motor Force Used for Wheelset Model')
legend('Total motor force from Simulink', ...
       'Motor force divided by four')