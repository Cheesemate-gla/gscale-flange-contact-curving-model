%% Curve-radius study

% This script compares the wheelset response on four curve radii.
% Prepare_Study_Input.m must be run first to create FMotor_out.

% Curve radius is the only study variable in this script.
% Therefore, keep the motor force, initial conditions and model parameters
% unchanged and repeat the same simulation for four curve radii.
% The resulting deviation and contact force can then be compared directly.

clc
close all

%% Find the model folder
projectDir = fileparts(mfilename('fullpath'));
cd(projectDir)

%% Check the motor-force input
if ~exist('FMotor_out','var')
    error('FMotor_out is missing. Run Prepare_Study_Input.m first.')
end

%% Prepare the wheelset motor force

% One equivalent wheelset uses one quarter of the total train motor force.
tMotor = FMotor_out.Time(:);
motorForce = squeeze(FMotor_out.Data);
motorForce = motorForce(:);
FMotor_6dof = timeseries(motorForce/4,tMotor);

%% Set the Simulink model paths
modelName = 'Wheelset_6DOF_Coupled';
sixdofBlock = [modelName '/6DOF (Euler Angles)'];
radiusBlock = [modelName '/Curve radius R'];

%% Set the study values
R_cases = [0.4, 0.6, 0.8, 1.0];
nR = numel(R_cases);
contactGap = 0.00175;
assessmentLimit = 0.002;
kf = 2.0e5;
cf = 1.2e3;

%% Prepare the Simulink model
load_system(modelName)
set_param(sixdofBlock,'mass_0','8.625', ...
    'inertia','diag([1e-5 1e-5 1e-5])', ...
    'xme_0','[0 0 0]','Vm_0','[0 0 0]', ...
    'eul_0','[0 0 0]','pm_0','[0 0 0]')
set_param(modelName,'Solver','ode45','StopTime','14', ...
    'MaxStep','0.002','RelTol','1e-5','AbsTol','1e-7')

%% Create empty result variables

% Each radius produces complete time histories and several summary values.
% Therefore, create storage for both types of results before the loop.
% Cell arrays store histories, while numeric arrays store single values.

time = cell(nR,1);
deviation = cell(nR,1);
contactForce = cell(nR,1);
curveSection = cell(nR,1);
maximumDeviation = zeros(nR,1);
peakForce = zeros(nR,1);
sustainedForce = zeros(nR,1);

% Some radii may not produce contact.
% Therefore, start first-contact time with NaN to show that no time has yet
% been identified.
firstContactTime = nan(nR,1);


contactDuration = zeros(nR,1);
contactEvents = zeros(nR,1);
assessmentLimitExceeded = false(nR,1);

%% Run every radius case
for k = 1:nR
    set_param(radiusBlock,'Value',num2str(R_cases(k),16))
    out = sim(modelName);

    %% Read the simulation outputs

    % Lateral deviation is needed to identify contact.
    % Curvature is also needed to separate the curve from the two straight sections.
    % Therefore, read both histories from the current simulation.

    t = out.Delta_6dof.Time(:);
    delta = squeeze(out.Delta_6dof.Data);
    delta = delta(:);
    curvature = squeeze(out.Curvature_6dof.Data);
    curvature = curvature(:);

    %% Reconstruct the modelled contact force

    % Flange force is not stored as a separate output in this study.
    % Therefore, reconstruct a post-processed force estimate from the saved
    % deviation using the same threshold, stiffness and damping values.

    % The damping term requires a deviation speed.
    % Therefore, estimate the rate of change from the saved deviation history.
    deltaRate = gradient(delta,t);

    % Contact remains inactive below the effective numerical threshold.
    % Therefore, calculate only the deviation beyond 1.75 mm.
    % max keeps penetration equal to zero before contact is activated.
    penetration = max(abs(delta)-contactGap,0);

    % The damping term depends on motion farther into or away from contact.
    % Therefore, use the sign of deviation to define positive outward motion.
    outwardSpeed = sign(delta).*deltaRate;

    % Start with zero contact force at every time point.
    % Force values are then calculated only where penetration is positive.
    force = zeros(size(delta));
    inContact = penetration > 0;

    % Combine the spring and damping terms during active contact.
    % Prevent a negative value because unilateral contact can push but cannot pull.
    force(inContact) = max(kf*penetration(inContact) + ...
        cf*outwardSpeed(inContact),0);

    %% Identify contact on the curve

    % The study concerns contact during curve negotiation.
    % Therefore, use positive curvature to identify the circular track section.
    % Count active contact only when it occurs on this section.

    onCurve = curvature > 0;
    activeContact = force > 0 & onCurve;

    %% Store the current time histories

    % The current force and deviation histories are needed for the later plots.
    % Therefore, store them together with the time and curve-section indicator.

    time{k} = t;
    deviation{k} = delta;
    contactForce{k} = force;
    curveSection{k} = onCurve;

    %% Calculate the result values

    % Use only the curved section when finding maximum deviation and peak force.
    % This prevents straight-track behaviour from changing the radius comparison.
    maximumDeviation(k) = max(abs(delta(onCurve)));
    peakForce(k) = max(force(onCurve));

    % Convert active contact into ones and zeros.
    % Integrating this indicator gives an estimate of total contact duration.
    contactDuration(k) = trapz(t,double(activeContact));

    % Check the 2.0 mm assessment limit separately from contact activation.
    assessmentLimitExceeded(k) = any(abs(delta) > assessmentLimit);

    % A change from false to true marks the start of a contact event.
    % Therefore, find these changes and count how many events occurred.
    starts = find(diff([false; activeContact]) == 1);
    contactEvents(k) = numel(starts);

    % First-contact time and sustained force can only be calculated when at
    % least one contact event exists.
    if ~isempty(starts)
        firstContactTime(k) = t(starts(1));

        % The force immediately after contact contains the short entry peak.
        % Therefore, wait 0.15 seconds before selecting the sustained-contact part.
        steadyPart = activeContact & t >= firstContactTime(k)+0.15;
        if any(steadyPart)

            % Use the median to represent the typical sustained force without allowing
            % a remaining short peak to control the result.
            sustainedForce(k) = median(force(steadyPart));
        end
    end
end

%% Create the result table
radiusSummary = table(R_cases(:),1./R_cases(:), ...
    maximumDeviation*1000,peakForce, ...
    sustainedForce,firstContactTime,contactDuration,contactEvents, ...
    assessmentLimitExceeded, ...
    'VariableNames',{'Radius_m','Curvature_1pm','MaxDelta_mm', ...
    'PeakFlangeForce_N','SustainedFlangeForce_N','FirstContact_s', ...
    'ContactDuration_s','ContactEvents','Exceeded2mm'});

disp(radiusSummary)

%% Plot the time-history comparison
comparisonFigure = figure('Name','Radius comparison');
tiledlayout(2,1)

%% Plot lateral deviation
nexttile
hold on
deviationLines = gobjects(nR,1);
for k = 1:nR
    onCurve = curveSection{k};
    deviationLines(k) = plot(time{k}(onCurve), ...
        deviation{k}(onCurve)*1000,'LineWidth',1.3);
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
title('Effect of curve radius on track deviation')
grid on
legend(deviationLines,compose('R = %.1f m',R_cases),'Location','best')

%% Plot the contact-force histories
nexttile
hold on
forceLines = gobjects(nR,1);
for k = 1:nR
    onCurve = curveSection{k};
    forceLines(k) = plot(time{k}(onCurve), ...
        contactForce{k}(onCurve),'LineWidth',1.3);
end
xlabel('Time (s)')
ylabel('Flange-contact force (N)')
title('Effect of curve radius on flange-contact force')
grid on
legend(forceLines,compose('R = %.1f m',R_cases),'Location','best')

%% Plot the force summary
summaryFigure = figure('Name','Radius study summary');
plot(R_cases,peakForce,'-o','LineWidth',1.5,'MarkerSize',7)
hold on
plot(R_cases,sustainedForce,'-s','LineWidth',1.5,'MarkerSize',7)
xlabel('Curve radius R (m)')
ylabel('Flange-contact force (N)')
title('Effect of curve radius on flange-contact force')
grid on
legend('Initial peak force','Sustained force','Location','best')

%% Save the study results

resultsDir = fullfile(projectDir,'radius_study_results');
if ~exist(resultsDir,'dir')
    mkdir(resultsDir)
end

writetable(radiusSummary,fullfile(resultsDir,'radius_study_summary.csv'))
save(fullfile(resultsDir,'radius_study_results.mat'), ...
    'R_cases','time','deviation','contactForce','curveSection', ...
    'radiusSummary')
exportgraphics(comparisonFigure, ...
    fullfile(resultsDir,'radius_time_histories.png'),'Resolution',300)
exportgraphics(summaryFigure, ...
    fullfile(resultsDir,'radius_force_summary.png'),'Resolution',300)
