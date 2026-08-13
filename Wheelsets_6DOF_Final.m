function [Fxyz,Mxyz,Curvature,delta] = ...
    Wheelsets_6DOF_Final(FMotor,Xe,Vb,Euler,omega_b,R)

% This function calculates the forces and moments on one wheelset.
% It also returns the track curvature and lateral deviation.

% FMotor is the motor force applied to this wheelset.
% Xe contains the current global position [x; y; z].
% Vb contains the current body-axis velocity [u; v; w].
% Euler contains the current roll, pitch and yaw angles.
% omega_b contains the current roll, pitch and yaw rates.
% R is the selected curve radius.

%% Set the model values

% One equivalent wheelset represents one quarter of the total train mass.
massW = 8.625;

% Set the track geometry values.
L1 = 5.4;
X2 = L1 + R; % Global x position of the second straight.

% Flange-contact model
contact_gap = 0.00175;
kf = 2.0e5; % Contact stiffness
cf = 1.2e3; % Contact damping

% Set the simple centring values.
k_center = 4; % Lateral centring stiffness
c_center = 12; % Lateral centring damping

% Set the simple yaw-controller values.
kpsi = 0.001; % Yaw-angle correction gain.
cpsi_damp = 0.0002; % Yaw-rate damping gain.

%% Read the current wheelset state

% The complete state vectors contain more values than required here.
% Therefore, take only the position, yaw angle and yaw rate needed by the
% planar track-following calculation.

xw = Xe(1); % Take the global x position from Xe.
yw = Xe(2); % Take the global y position from Xe.
psi = Euler(3); % Take the yaw angle from the Euler-angle vector.
yaw_rate = omega_b(3); % Take the yaw rate from the angular-velocity vector.

%% Convert velocity to global axes

% The Simulink block gives velocity in the wheelset body axes.
% The track calculation uses global axes.

cpsi = cos(psi); % Calculate the cosine of the current yaw angle.
spsi = sin(psi); % Calculate the sine of the current yaw angle.
Tbe = [cpsi, -spsi; spsi, cpsi]; % Build the matrix from body axes to global axes.
Teb = Tbe.'; % Transpose the matrix to convert from global axes back to body axes.
v_global = Tbe*Vb(1:2); % Convert the horizontal body velocity into global velocity.

%% Find the current track section

% Lateral deviation depends on the current track section.
% Therefore, separate the route into the first straight, the circular curve and the second straight.
% For each section, calculate curvature, deviation, normal and tangent.

% First check whether the wheelset is on the first straight.
if xw < L1
    Curvature = 0; % The first straight has no curvature.
    delta = -yw; % Calculate signed deviation from the first track centreline.
    normal_out = [0; -1]; % Set the outward normal direction of the first straight.
    tangent = [1; 0]; % Set the forward direction of the first straight.

    % Next check whether the wheelset is on the quarter-circle curve.
elseif yw < R
    dx = xw - L1;  % Find the wheelset x position relative to the curve centre.
    dy = yw - R; % Find the wheelset y position relative to the curve centre.

    % Calculate the distance between the wheelset and curve centre.
    % The small lower limit prevents division by zero.
    radius_now = max(hypot(dx,dy),1e-9);

    Curvature = 1/R;
    delta = radius_now - R;
    normal_out = [dx; dy]/radius_now;  % Find the outward unit-normal direction of the curve.
    tangent = [-normal_out(2); normal_out(1)];  % Rotate the normal direction by 90 degrees to find the tangent.
else
    Curvature = 0;
    delta = xw - X2; % The second track centreline is at x = X2.
    normal_out = [1; 0];
    tangent = [0; 1];
end % End of the track-section check.

%% Find the track direction and speed

% Calculate the direction of the current track section.
psi_track = atan2(tangent(2),tangent(1));

% Project global velocity onto the track direction.
% max prevents a negative forward speed.
V_track = max(dot(v_global,tangent),0);

%% Calculate the simplified tread-guidance force

% Curving requires an inward lateral force.
% Therefore, first estimate the required force from mass, speed and curvature.
% Then limit the tread contribution to the prescribed maximum of 6 N.

F_required = massW*V_track^2*Curvature; % Estimate the lateral force needed to follow the curve.
F_tread_limit = 6;

% Apply either the required force or the maximum available force.
% The negative sign makes the force act towards the curve centre.
F_curve_global = -min(F_required,F_tread_limit)*normal_out;

%% Calculate the simplified centring force

% Tread guidance alone does not return the wheelset smoothly to the centreline.
% Therefore, use deviation for the restoring part and normal speed for damping.

normal_speed = dot(v_global,normal_out); % Find the wheelset speed in the outward normal direction.

% Use stiffness and damping to move the wheelset towards the centreline.
F_center_global = ...
    -(k_center*delta + c_center*normal_speed)*normal_out;

%% Calculate the modelled flange-contact force

F_flange_global = [0; 0]; % Start with zero flange-contact force.

% Contact is activated after the 1.75 mm effective threshold is exceeded.
if abs(delta) > contact_gap

    % Find which side of the track has crossed the threshold.
    side = sign(delta);

    % Calculate only the deviation beyond the contact threshold.
    penetration = abs(delta) - contact_gap;

    % Find the speed moving farther out on the contacted side.
    outward_speed = side*normal_speed;

    % Calculate the contact magnitude from stiffness and damping.
    % max prevents the model from producing a pulling contact force.
    contact_magnitude = ...
        max(kf*penetration + cf*outward_speed,0);

    % Make the contact force act back towards the track centreline.
    F_flange_global = -side*contact_magnitude*normal_out;
end % End of the flange-contact check.

%% Convert the lateral forces to body axes

% The three lateral-force parts are currently expressed in global axes.
% Therefore, add them first and then convert the total back to body axes for the Simulink 6DOF block.

F_lateral_body = Teb*(F_curve_global + ...
    F_center_global + F_flange_global);

%% Calculate the longitudinal force

% Use only positive forward speed in the resistance equation.
V_forward = max(Vb(1),0);
R_D_total = 4.7 + 0.095*V_forward + 0.002*V_forward^2;
R_D_share = R_D_total/4;
X_net = FMotor - R_D_share;

% Do not allow resistance to move the stationary wheelset backwards
if V_forward <= 1e-4 && X_net < 0

    X_net = 0; % Set the longitudinal force to zero while the wheelset is stationary.
end % End of the stationary-wheelset check.

%% Combine the force components

% Longitudinal and track forces are now available in body axes.
% Therefore, combine them into the three force components required by Simulink.
% No vertical force is added by this reduced-order planar calculation.

X = X_net + F_lateral_body(1); % Add the longitudinal force and the body-x part of the track forces.
Y = F_lateral_body(2); % Use the body-y part of the track forces as the lateral force.
Z = 0;

%% Calculate the track-following yaw moment

% The wheelset heading should follow the direction of the track.
% Therefore, compare the current yaw angle and yaw rate with the required track angle and track yaw rate.

psi_err = atan2(sin(psi-psi_track),cos(psi-psi_track)); % Find the smallest angle between the wheelset and track directions.
r_track = V_track*Curvature;
yaw_rate_err = yaw_rate - r_track;

L = 0;
M = 0;
N = -kpsi*psi_err - cpsi_damp*yaw_rate_err; % Use the angle and yaw-rate errors to calculate the yaw moment.

Fxyz = [X; Y; Z]; % Return the total body-axis force vector.
Mxyz = [L; M; N]; % Return the body-axis moment vector.

end % End of the wheelset force function.
