% Define a MATLAB System object for calculating the train resistance.

classdef DavisResistance < matlab.System

    % Calculate the running resistance and total mass of the selected train.
    % First select the train configuration.
    % Then combine the locomotive and wagon values.
    % Finally, use the train speed to calculate the Davis resistance.

    % These variables can only be accessed inside this class.
    properties (Access = private)

        R_D % Calculated Davis resistance.
        train_mass % Total mass of the selected train.
        config % Selected train configuration.

    end

    % The following method runs during each Simulink calculation step.

    methods (Access = protected)

        % V is the current train speed.
        % The function returns resistance, total mass and configuration.

        % Repeat the resistance calculation at each Simulink time step.
        % Use the current train speed V and return the resistance and total mass.
        function [R_D,train_mass,Config] = stepImpl(~,V)

            %% Select configuration
            % 1 = loco only
            % 2 = loco + 1 wagon
            % 3 = loco + 2 wagons
            % 4 = loco + 3 wagons

            % Use the complete train with one locomotive and three wagons.
            Config = 4;

            %% Base masses
            % Set the mass of the locomotive and one wagon.
            mass_loco = 10.5;   % kg
            mass_wag  = 8.0;    % kg per wagon

            %% Base Davis coefficients

            % First set the Davis coefficients for the locomotive.
            A_loco = 1.4;     % N
            B_loco = 0.02;    % N*s/m
            C_loco = 0.002;   % N*s^2/m^2

            % Next set the Davis coefficients for one wagon.
            A_wag  = 1.1;     % N
            B_wag  = 0.025;   % N*s/m

            %% Determine number of wagons

            % Convert the selected configuration into the number of wagons.
            if Config == 1
                N = 0;
            elseif Config == 2
                N = 1;
            elseif Config == 3
                N = 2;
            elseif Config == 4
                N = 3;
            else
                N = 0;
            end

            %% Compute Davis coefficients

            % The vehicle coefficients must now be combined for the complete train.
            % Add the resistance of every selected wagon to the locomotive values.
            % Keep the locomotive C value because no separate wagon C value is used.

            % Add the constant resistance of all selected vehicles.
            A = A_loco + N * A_wag;
            % Add the speed-dependent resistance of all selected vehicles.
            B = B_loco + N * B_wag;
            % No separate wagon C value is included in this model.
            C = C_loco;

            %% Compute total train mass
            train_mass = mass_loco + (N * mass_wag);   % kg

            %% Compute Davis resistance

            % All train coefficients are now available.
            % Therefore, apply the Davis equation using the current speed V.
            % The calculated resistance is returned to the Simulink model.

            R_D = A + (B)*V + (C)*V^2;

        end
    end
end
