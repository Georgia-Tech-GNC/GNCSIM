classdef RockSimMotor < core.helpers.BaseComponent
    % This file is vibecoded to make the demo work, please don't judge too harshly :)
    % It reads a rocksim thrust curve file and provides the mass, cg, thrust, and inertia

    properties (SetAccess = private)
        motorName            (1, 1) string
        motorThrust          (1, 1) timeseries
        motorMass            (1, 1) timeseries
        motorCG              (1, 1) timeseries % Distance from leading edge toward aft
        motorLength          (1, 1) double
        motorDiameter        (1, 1) double
        dryMass              (1, 1) double
        initialPropellantMass (1, 1) double
    end

    methods
        function obj = RockSimMotor(motorName, rockSimFilepath)
            % RockSimMotor Construct a named motor property source
            arguments
                motorName       (1, 1) string
                rockSimFilepath (1, 1) string
            end

            obj.motorName = motorName;
            obj.name      = "RockSimMotor" + motorName;
            [obj.motorThrust, obj.motorMass, obj.motorCG, obj.motorDiameter, obj.motorLength] = ...
                demoPkg.RockSimMotor.readRockSim(rockSimFilepath);

            obj.dryMass               = obj.motorMass.Data(end);
            obj.initialPropellantMass = obj.motorMass.Data(1) - obj.dryMass;

            % Component provides mass, cg, thrust, and inertia of motor
            obj.addOutput(core.PropertyMetadata(obj.propertyName("Mass"),    "double", [1, 1]));
            obj.addOutput(core.PropertyMetadata(obj.propertyName("CG"),      "double", [1, 1]));
            obj.addOutput(core.PropertyMetadata(obj.propertyName("Thrust"),  "double", [1, 1]));
            obj.addOutput(core.PropertyMetadata(obj.propertyName("Inertia"), "double", [3, 1]));
        end

        function contribution = step(obj, rocketState, rocketProperties)
            % step Publish the motor properties at the current time
            time = rocketState.time;

            if time < obj.motorThrust.Time(1)
                mass   = obj.motorMass.Data(1);
                cg     = obj.motorCG.Data(1);
                thrust = 0;
            elseif time > obj.motorThrust.Time(end)
                mass   = obj.motorMass.Data(end);
                cg     = obj.motorCG.Data(end);
                thrust = 0;
            else
                mass   = resample(obj.motorMass,   time).Data;
                cg     = resample(obj.motorCG,     time).Data;
                thrust = resample(obj.motorThrust, time).Data;
            end

            propellantMass = max(mass - obj.dryMass, 0);
            dryCG          = obj.motorLength / 2;

            if propellantMass > 0
                propellantCG     = (mass * cg - obj.dryMass * dryCG) / propellantMass;
                propellantLength = obj.motorLength * propellantMass / obj.initialPropellantMass;
            else
                propellantCG     = cg;
                propellantLength = 0;
            end

            dryInertia        = (1/16) * obj.dryMass * obj.motorDiameter^2 ...
                              + (1/12) * obj.dryMass * obj.motorLength^2;
            propellantInertia = (1/16) * propellantMass * obj.motorDiameter^2 ...
                              + (1/12) * propellantMass * propellantLength^2;

            longitudinalInertia = (1/8) * mass * obj.motorDiameter^2;
            lateralInertia      = dryInertia + obj.dryMass * (dryCG - cg)^2 ...
                                + propellantInertia + propellantMass * (propellantCG - cg)^2;

            rocketProperties.(obj.propertyName("Mass"))    = mass;
            rocketProperties.(obj.propertyName("CG"))      = cg;
            rocketProperties.(obj.propertyName("Thrust"))  = thrust;
            rocketProperties.(obj.propertyName("Inertia")) = ...
                [lateralInertia; lateralInertia; longitudinalInertia];
            contribution = core.DynamicsContribution();
        end
    end

    methods (Access = private)
        function name = propertyName(obj, quantity)
            % propertyName Return the shared property name for this motor
            name = obj.motorName + "Motor" + quantity;
        end
    end

    methods (Static)
        function [force, mass, cg, diameter, length] = readRockSim(filename)
            % readRockSim Read thrust and mass data from a RockSim engine file
            arguments
                filename (1, 1) string
            end
            doc     = xmlread(filename);
            engines = doc.getElementsByTagName('engine');
            assert(engines.getLength() == 1, "RockSimMotor:EngineCount", "RockSim files must contain exactly one engine.");
            engine = engines.item(0);
            nodes  = engine.getElementsByTagName('eng-data');
            n      = nodes.getLength();
            if n == 0
                error("RockSimMotor:MissingData", "No eng-data elements found in RockSim XML file.");
            end

            dryMass  = str2double(char(engine.getAttribute('initWt'))) ...
                     - str2double(char(engine.getAttribute('propWt')));
            diameter = str2double(char(engine.getAttribute('dia'))) / 1e3;
            length   = str2double(char(engine.getAttribute('len'))) / 1e3;
            t = zeros(n, 1);
            f = zeros(n, 1);
            m = zeros(n, 1);
            c = zeros(n, 1);
            for i = 1:n
                node = nodes.item(i-1);
                t(i) = str2double(char(node.getAttribute('t')));
                f(i) = str2double(char(node.getAttribute('f')));
                m(i) = dryMass + str2double(char(node.getAttribute('m')));
                c(i) = str2double(char(node.getAttribute('cg')));
            end

            force = timeseries(f,       t, 'Name', 'Force');
            mass  = timeseries(m / 1e3, t, 'Name', 'Motor Mass');
            cg    = timeseries(c / 1e3, t, 'Name', 'Motor Center of Gravity');
            force.DataInfo.Units = 'N';
            mass.DataInfo.Units  = 'kg';
            cg.DataInfo.Units    = 'm';
            force.TimeInfo.Units = 'seconds';
            mass.TimeInfo.Units  = 'seconds';
            cg.TimeInfo.Units    = 'seconds';
        end
    end
end
