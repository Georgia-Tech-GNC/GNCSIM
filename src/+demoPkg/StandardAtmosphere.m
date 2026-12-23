classdef StandardAtmosphere < core.helpers.BaseComponent
    % StandardAtmosphere Calculates some environmental variables as a function of altitude

    methods
        function obj = StandardAtmosphere()
            obj.name = "StandardAtmosphere";
            obj.addOutput(core.PropertyMetadata("airPressure",     "double", [1, 1]));
            obj.addOutput(core.PropertyMetadata("airTemperature",  "double", [1, 1]));
            obj.addOutput(core.PropertyMetadata("airDensity",      "double", [1, 1]));
            obj.addOutput(core.PropertyMetadata("airSpeedOfSound", "double", [1, 1]));
        end

        function contribution = step(~, rocketState, rocketProperties)
            altitude    = max(rocketState.position(3), 0);
            temperature = 288.15 - 0.0065 * altitude;
            pressure    = 101325 * (temperature / 288.15)^5.25588;

            rocketProperties.airPressure     = pressure;
            rocketProperties.airTemperature  = temperature;
            rocketProperties.airDensity      = pressure / (287.05 * temperature);
            rocketProperties.airSpeedOfSound = sqrt(1.4 * 287.05 * temperature);
            contribution                     = core.DynamicsContribution();
        end
    end
end
