%% Flange-contact checks

% The contact model should be checked under simple and controlled conditions.
% Therefore, use the same curve and motor-force input for every case.
% Change only the initial lateral state so that its effect can be compared.

% Run Prepare_Study_Input.m before this script.

clc
close all

projectDir = fileparts(mfilename('fullpath'));
cd(projectDir)

%% Check the motor-force input

if ~exist('FMotor_out','var')
    error('FMotor_out is missing. Run Prepare_Study_Input.m first.')
end

%% Prepare the wheelset motor force
tMotor = FMotor_out.Time(:);
motorForce = squeeze(FMotor_out.Data);
motorForce = motorForce(:); % Make sure the motor-force values form one column.

% One equivalent wheelset uses one quarter of the total train motor force.
% Create the timeseries used by the wheelset Simulink model.
FMotor_6dof = timeseries(motorForce/4,tMotor);

%% Set the Simulink model paths
modelName = 'Wheelset_6DOF_Coupled';
sixdofBlock = [modelName '/6DOF (Euler Angles)'];
radiusBlock = [modelName '/Curve radius R'];

%% Set the study values

curveRadius = 0.6;
contactGap = 0.00175;
assessmentLimit = 0.002;
kf = 2.0e5;
cf = 1.2e3;

%% Define the four controlled cases

% A centred case is required as the main reference.
% Positive and negative offsets are then used to check both contact sides.
% A lateral-velocity case is added to check contact caused by motion rather
% than by an initial position.

caseNames = {'Centred start'; ...
    '+1.90 mm initial offset'; ...
    '-1.90 mm initial offset'; ...
    '+20 mm/s lateral velocity'};

initialY = [0, 0.00190, -0.00190, 0];
initialVy = [0, 0, 0, 0.020];
nCases = numel(caseNames);

%% Prepare the Simulink model

% The model structure remains the same for every case.
% Therefore, load it once and set the common mass, inertia, radius and
% solver values before changing the individual initial conditions.

load_system(modelName)

% Set the equivalent wheelset mass, inertia, angle and angular velocity.
set_param(sixdofBlock,'mass_0','8.625', ...
    'inertia','diag([1e-5 1e-5 1e-5])', ...
    'eul_0','[0 0 0]','pm_0','[0 0 0]')

% Pass the selected curve radius to the Simulink model.
set_param(radiusBlock,'Value',num2str(curveRadius,16))

% Use a small maximum step to resolve the short contact-force peak.
set_param(modelName,'Solver','ode45','StopTime','14', ...
    'MaxStep','0.0002','RelTol','1e-7','AbsTol','1e-9')

%% Create empty result variables
time = cell(nCases,1);
deviation = cell(nCases,1);
contactForce = cell(nCases,1);
maximumDeviation = zeros(nCases,1);
peakForce = zeros(nCases,1);
contactTime = zeros(nCases,1);
assessmentLimitExceeded = false(nCases,1);

%% Run the four cases
for k = 1:nCases
    initialPosition = sprintf('[0 %.12g 0]',initialY(k)); % Convert the selected lateral position into Simulink vector text.
    initialVelocity = sprintf('[0 %.12g 0]',initialVy(k)); % Convert the selected lateral velocity into Simulink vector text.

    % Pass the current position and velocity to the 6DOF block.
    set_param(sixdofBlock,'xme_0',initialPosition, ...
        'Vm_0',initialVelocity)

    out = sim(modelName);

    % Keep the centred result for the later baseline figure.
    if k == 1

        % The first case is the centred baseline case.
        baselineOut = out;
    end

    %% Read the current simulation result

    t = out.Delta_6dof.Time(:); % Read the common time values used for lateral deviation.
    delta = squeeze(out.Delta_6dof.Data); % Read the lateral-deviation values.
    delta = delta(:);

    % Read the states needed for the same contact calculation as the model
    position = squeeze(out.Xe_6dof.Data);
    velocity = squeeze(out.Vb_6dof.Data);
    angles = squeeze(out.Euler_6dof.Data);

    %% Check the shape of the saved data

    % Transpose position if time is stored along the second dimension.
    if size(position,1) ~= numel(out.Xe_6dof.Time)

        % Put time along the rows of the position matrix.
        position = position.';
    end

    % Transpose velocity if time is stored along the second dimension.
    if size(velocity,1) ~= numel(out.Vb_6dof.Time)

        % Put time along the rows of the velocity matrix.
        velocity = velocity.';
    end

    % Transpose angles if time is stored along the second dimension.
    if size(angles,1) ~= numel(out.Euler_6dof.Time)

        % Put time along the rows of the angle matrix.
        angles = angles.';
    end

    %% Put all states on the same time points

    % Position, velocity, angles and deviation may use different saved time points.
    % Direct comparison would therefore use mismatched states.
    % Interpolate the required states onto the deviation time vector first.
    position = interp1(out.Xe_6dof.Time(:),position,t);
    velocity = interp1(out.Vb_6dof.Time(:),velocity,t);
    angles = interp1(out.Euler_6dof.Time(:),angles,t);

    %% Reconstruct the modelled contact force

    % Flange force is not stored as a separate Simulink output.
    % Therefore, reconstruct it from the saved deviation and wheelset states.
    % Use the same threshold, stiffness and damping values as the wheelset model.

    force = zeros(size(delta));

    % Begin with zero contact force at every time point.

    % Track-normal direction and outward speed change as the wheelset moves.
    % Therefore, repeat the contact calculation at every saved time point.
    for j = 1:numel(t)

        % Read the current global x position.
        xw = position(j,1);

        % Read the current global y position.
        yw = position(j,2);

        if xw < 5.4

            % The first-straight outward direction is negative global y.
            normalOut = [0; -1];

            % Check whether the wheelset is on the quarter-circle curve.
        elseif yw < curveRadius

            dx = xw - 5.4;
            dy = yw - curveRadius;

            % Convert the centre-to-wheelset vector into a unit vector.
            % The small limit prevents division by zero.
            normalOut = [dx; dy]/max(hypot(dx,dy),1e-9);
        else

            % The second-straight outward direction is positive global x.
            normalOut = [1; 0];
        end % End of the track-normal calculation.

        % Velocity is saved in body axes, but the track normal uses global axes.
        % Therefore, use the current yaw angle to convert the horizontal velocity.
        psi = angles(j,3); % Read the current wheelset yaw angle.

        % Build the body-to-global rotation matrix.
        bodyToGlobal = [cos(psi), -sin(psi); ...
            sin(psi), cos(psi)];

        % Convert the horizontal velocity into global axes.
        globalVelocity = bodyToGlobal*velocity(j,1:2).';

        % Calculate contact only after the effective threshold is exceeded.
        if abs(delta(j)) > contactGap
            side = sign(delta(j)); % Which side
            penetration = abs(delta(j)) - contactGap; % Calculate the deviation beyond the 1.75 mm threshold.
            outwardSpeed = side*dot(globalVelocity,normalOut); % Find the velocity moving outwards on the contacted side.

            % Reconstruct the same spring-damper contact magnitude.
            % max prevents the contact model from producing tension.
            force(j) = max(kf*penetration + cf*outwardSpeed,0);
        end % End of the contact-threshold check.
    end % End of the time-point loop.

    %% Calculate one set of results for the current case
    time{k} = t;
    deviation{k} = delta;
    contactForce{k} = force;
    maximumDeviation(k) = max(abs(delta));
    peakForce(k) = max(force);
    contactTime(k) = trapz(t,double(force > 0));
    assessmentLimitExceeded(k) = any(abs(delta) > assessmentLimit);
end

%% Create the result table

flangeSummary = table(caseNames,initialY(:)*1000,initialVy(:)*1000, ...
    maximumDeviation*1000,peakForce,contactTime,assessmentLimitExceeded, ...
    'VariableNames',{'Case','InitialOffset_mm','InitialVelocity_mm_s', ...
    'MaximumDeviation_mm','PeakContactForce_N','ContactTime_s', ...
    'Exceeded2mm'});

disp(flangeSummary)

%% Plot the controlled-case comparison
figure('Name','Flange-contact checks')
tiledlayout(2,1)

%% Plot lateral deviation
nexttile
hold on
deviationLines = gobjects(nCases,1);
for k = 1:nCases
    deviationLines(k) = plot(time{k},deviation{k}*1000,'LineWidth',1.3);
end
ylim([-2.15 2.15])

yline(assessmentLimit*1000,'--','Assessment limit: +2.0 mm', ...
    'LabelHorizontalAlignment','left')
yline(-assessmentLimit*1000,'--','Assessment limit: -2.0 mm', ...
    'LabelHorizontalAlignment','left')

yline(contactGap*1000,':','Effective threshold: +1.75 mm', ...
    'LabelHorizontalAlignment','right')
yline(-contactGap*1000,':','Effective threshold: -1.75 mm', ...
    'LabelHorizontalAlignment','right')
xlabel('Time (s)')
ylabel('Track deviation (mm)')
title('Wheelset track deviation')
grid on
legend(deviationLines,caseNames,'Location','best')

%% Plot contact force
nexttile
hold on
forceLines = gobjects(nCases,1);
for k = 1:nCases
    forceLines(k) = plot(time{k},contactForce{k},'LineWidth',1.3);
end
xlabel('Time (s)')
ylabel('Flange-contact force (N)')
title('Calculated flange-contact force')
grid on
legend(forceLines,caseNames,'Location','best')

%% Reset the model

% The final loop case leaves a lateral velocity in the Simulink block.
% Therefore, return the model to a centred and stationary state before any
% later simulation is run.
set_param(sixdofBlock,'xme_0','[0 0 0]','Vm_0','[0 0 0]')

%% Plot the baseline curving response

X = squeeze(baselineOut.Xe_6dof.Data);
yaw = squeeze(baselineOut.Euler_6dof.Data(:,3));
tYaw = baselineOut.Euler_6dof.Time;

t = baselineOut.Delta_6dof.Time;
delta = squeeze(baselineOut.Delta_6dof.Data);
curvature = squeeze(baselineOut.Curvature_6dof.Data);

figure
tiledlayout(2,2,'TileSpacing','compact')

%% Plot the wheelset trajectory
nexttile
phi = linspace(-pi/2,0,100);
h1 = plot([0 5.4],[0 0],'--');
hold on
plot(5.4+0.6*cos(phi),0.6+0.6*sin(phi),'--')
plot([6 6],[0.6 max(X(:,2))],'--')
h2 = plot(X(:,1),X(:,2),'LineWidth',1.4);
axis equal
grid on
xlabel('Global x position (m)')
ylabel('Global y position (m)')
title('(a) Wheelset trajectory')
legend([h1 h2],'Track centreline','Wheelset path')

%% Plot track curvature
nexttile
plot(t,curvature,'LineWidth',1.4)
grid on
xlabel('Time (s)')
ylabel('Curvature (m^{-1})')
title('(b) Track curvature')

%% Plot lateral deviation
nexttile
plot(t,delta*1000,'LineWidth',1.4)
hold on
yline(1.75,':')
yline(-1.75,':')
yline(2,'--')
yline(-2,'--')
grid on
ylim([-2.1 2.1])
xlabel('Time (s)')
ylabel('Track deviation (mm)')
title('(c) Lateral deviation')

%% Plot yaw response
nexttile
plot(tYaw,rad2deg(yaw),'LineWidth',1.4)
grid on
xlabel('Time (s)')
ylabel('Yaw angle (deg)')
title('(d) Yaw response')

exportgraphics(gcf,'figure_5_2_baseline_curving.png', ...
    'Resolution',300)
