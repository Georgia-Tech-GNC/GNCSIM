classdef StaticMotor < core.helpers.BaseComponent
    % StaticMotor Adds a fixed motor's thrust and mass properties.
    %   Motor coordinates use +z toward the leading edge.

    properties (SetAccess = private)
        motorName        (1, 1) string
        motorPosition    (3, 1) double
        motorOrientation (4, 1) double
    end

    methods
        function obj = StaticMotor(motorName, motorPosition, motorOrientation)
            % StaticMotor Construct a fixed motor position
            arguments
                motorName        (1, 1) string
                motorPosition    (3, 1) double
                motorOrientation (4, 1) double
            end

            obj.motorName = motorName;
            obj.providesForce    = true;
            obj.providesMass     = true;
            obj.name             = "StaticMotor" + motorName;
            obj.motorPosition    = motorPosition;
            obj.motorOrientation = motorOrientation / norm(motorOrientation);

            % Component needs mass, cg, thrust, and inertia of motor
            obj.addInput(core.PropertyMetadata(obj.propertyName("Mass"),    "double", [1, 1]));
            obj.addInput(core.PropertyMetadata(obj.propertyName("CG"),      "double", [1, 1]));
            obj.addInput(core.PropertyMetadata(obj.propertyName("Thrust"),  "double", [1, 1]));
            obj.addInput(core.PropertyMetadata(obj.propertyName("Inertia"), "double", [3, 1]));
        end

        function contribution = step(obj, ~, rocketProperties)
            % step Return the motor's current thrust and mass contribution
            mass             = rocketProperties.(obj.propertyName("Mass"));
            motorCG          = rocketProperties.(obj.propertyName("CG"));
            thrust           = rocketProperties.(obj.propertyName("Thrust"));
            principalMoments = rocketProperties.(obj.propertyName("Inertia"));

            % Convert force and mass values into body frame
            force    = obj.motorToBody([0; 0; thrust]);
            cg       = obj.motorPosition + obj.motorToBody([0; 0; -motorCG]);
            rotation = [obj.motorToBody([1; 0; 0]), obj.motorToBody([0; 1; 0]), obj.motorToBody([0; 0; 1])];
            inertia  = rotation * diag(principalMoments) * rotation';

            contribution = core.DynamicsContribution(force, zeros(3, 1), ...
                obj.motorPosition, mass, cg, inertia);
        end
    end

    methods (Access = private)
        function name = propertyName(obj, quantity)
            % propertyName Return the shared property name for this motor
            name = obj.motorName + "Motor" + quantity;
        end

        function vector = motorToBody(obj, vector)
            % motorToBody Rotate a vector from motor to body coordinates
            scalar    = obj.motorOrientation(1);
            imaginary = obj.motorOrientation(2:4);
            vector    = vector + 2*cross(imaginary, cross(imaginary, vector) + scalar*vector);
        end
    end
end
