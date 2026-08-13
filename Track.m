% Define a MATLAB System object for the original track model.
classdef Track < matlab.System

    % Calculate the track curvature and gradient from the vehicle position.
    % First define the track geometry.
    % Then identify the current track section.
    % Finally, return the curvature and gradient to Simulink.

    % This class calculates the track curvature and gradient.
    % It is adapted from the supplied G-scale train model.

    % The following method runs during each Simulink calculation step.
    methods (Access = protected)

        % x and y are the current vehicle positions.
        % Repeat the track calculation at each Simulink time step.
        % Use the current x and y positions to find the active track section.
        % Keep the original curve inputs for compatibility with the Simulink model.
        function [Curvature,theta] = stepImpl(~,x,y,CurveEntry1,CurveExit1,CurveEntry2,CurveExit2)

            %% Curvature

            % Keep the original input names even though they are not used
            % directly in the simplified track calculation.

            % Set the curve flag to one so that the curved track is active.
            CurveFlag = 1;

            % Define the straight-quarter-circle-straight track geometry.

            % The route contains a first straight, a quarter-circle curve and a second
            % straight. Therefore, the curve starting position and radius are required.
            % A small tolerance is also used to avoid problems at section boundaries.
            L1 = 5.4;        % Global x position where the curve starts, in m.
            R  = 0.6;        % Radius of the quarter-circle curve, in m.
            tol = 1e-6;      % Small tolerance used when comparing positions.

            % The longitudinal model does not calculate lateral motion.
            % An effective y position is therefore found from the known
            % quarter-circle geometry.

            % First check whether the vehicle is on the first straight.
            % The original longitudinal model does not integrate lateral position.
            % The x position is therefore used with the known track geometry to estimate
            % an effective y position.
            % This effective position allows the active track section to be identified.
            if x < L1

                % Before the curve, use the y position supplied by Simulink.
                y_eff = y;

                % Next check whether x is inside the curved-track region.
            elseif (x >= L1) && (x <= L1 + R)

                % Find the longitudinal distance travelled into the curve.
                dx_curve = x - L1;

                % Calculate the corresponding y position on the circle.
                % max prevents the value inside sqrt from becoming negative.
                y_eff = R - sqrt(max(R^2 - dx_curve^2, 0));

            else

                % After the curve, the track centreline remains at y = R.
                y_eff = R;
            end

            % Calculate curvature only when the curve is enabled.
            if CurveFlag == 1

                % The vehicle is on the first straight before the curve.
                if (x < L1) && (abs(y_eff) < tol)

                    % A straight track has zero curvature.
                    Curvature = 0;

                    % The vehicle is between the start and end of the curve.
                elseif (L1 <= x) && (y_eff < R)

                    % A constant-radius curve has curvature equal to 1/R.
                    Curvature = 1/R;

                    % The vehicle has reached the second straight.
                elseif (y_eff >= R)

                    % The second straight also has zero curvature.
                    Curvature = 0;



                else

                    % Use zero curvature if no earlier condition is met.
                    Curvature = 0;

                end % End of the track-section check.



            else

                % Use a fully straight track when the curve is disabled.
                Curvature = 0;

            end % End of the curve flag check.

            %% Gradients

            % Curvature describes the horizontal track shape.
            % The vertical slope must be calculated separately.
            % Therefore, check the x position again to identify the gradient section.

            % Set the gradient flag to one so that the slope is active.

            GradientFlag = 1;

            % The gradient is applied between x = 10 m and x = 15 m.
            if GradientFlag == 1

                if (10 <= x) && (x < 15)

                    theta = asind(1/60);



                else

                    theta = 0;

                end % End of the gradient-section check.

            else

                theta = 0;

            end % End of the gradient flag check.

        end % End of the calculation performed at each step.

    end % End of the protected methods.

end % End of the Track class.
