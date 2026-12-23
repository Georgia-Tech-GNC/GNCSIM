classdef Barrowman < core.helpers.BaseComponent
    % This class is vibecoded, it's just a placeholder since we should be using
    % a proper model like Rasaero anyway. Its a questionable implementation of
    % the barrowman equations
    properties (SetAccess = private)
        mass
        cg
        inertiaTensor
        referenceArea
        dragCoefficient
        normalCoefficientDerivative
        centerOfPressure
        noseCoefficient
        noseCenterOfPressure
        finCoefficientNumerator
        finAspectTerm
        finCenterOfPressure
    end

    methods
        function obj = Barrowman(options)
            arguments
                options.Mass                         (1, 1) double
                options.CenterOfGravityFromNose      (1, 1) double
                options.LongitudinalInertia          (1, 1) double
                options.LateralInertia               (1, 1) double
                options.Length                       (1, 1) double
                options.NoseLength                   (1, 1) double
                options.NoseShape                    (1, 1) string = "conical"
                options.NoseShapeParameter           (1, 1) double = 1
                options.Diameter                     (1, 1) double
                options.FinCount                     (1, 1) double
                options.FinRootChord                 (1, 1) double
                options.FinTipChord                  (1, 1) double
                options.FinSpan                      (1, 1) double
                options.FinSweep                     (1, 1) double
                options.DragCoefficient              (1, 1) double = 0.5
            end

            obj.name          = "Barrowman";
            obj.providesForce = true;
            obj.providesMass  = true;
            obj.addInput(core.PropertyMetadata("airDensity",      "double", [1, 1]));
            obj.addInput(core.PropertyMetadata("airSpeedOfSound", "double", [1, 1]));

            obj.mass            = options.Mass;
            obj.cg              = [0; 0; -options.CenterOfGravityFromNose];
            obj.inertiaTensor   = diag([options.LateralInertia, options.LateralInertia, options.LongitudinalInertia]);
            obj.referenceArea   = pi * options.Diameter^2 / 4;
            obj.dragCoefficient = options.DragCoefficient;

            switch options.NoseShape
                case "conical"
                    noseVolumeRatio = 1 / 3;
                case "parabolic"
                    k               = options.NoseShapeParameter;
                    noseVolumeRatio = (4 / 3 - k + k^2 / 5) / (2 - k)^2;
                otherwise
                    error("Barrowman:InvalidNoseShape", "Unsupported nose shape '%s'.", options.NoseShape);
            end

            radius                      = options.Diameter / 2;
            midChord                    = hypot(options.FinSpan, options.FinSweep ...
                                              + (options.FinTipChord - options.FinRootChord) / 2);
            obj.noseCoefficient         = 2;
            obj.noseCenterOfPressure    = (1 - noseVolumeRatio) * options.NoseLength;
            obj.finCoefficientNumerator = (1 + radius / (options.FinSpan + radius)) ...
                                           * 4 * options.FinCount * (options.FinSpan / options.Diameter)^2;
            obj.finAspectTerm           = 2 * midChord / (options.FinRootChord + options.FinTipChord);
            obj.finCenterOfPressure     = options.Length - options.FinRootChord ...
                                         + options.FinSweep / 3 * (options.FinRootChord + 2 * options.FinTipChord) ...
                                                                   / (options.FinRootChord + options.FinTipChord) ...
                                         + (options.FinRootChord + options.FinTipChord ...
                                            - options.FinRootChord * options.FinTipChord ...
                                            / (options.FinRootChord + options.FinTipChord)) / 6;

            [obj.normalCoefficientDerivative, obj.centerOfPressure] = obj.aerodynamics(0);
        end

        function contribution = step(obj, rocketState, rocketProperties)
            mach                         = norm(rocketState.velocity) / rocketProperties.airSpeedOfSound;
            [normalCoefficient, forceAt] = obj.aerodynamics(mach);
            velocity                     = rocketState.velocity + cross(rocketState.omega, forceAt);
            speed    = norm(velocity);
            force    = zeros(3, 1);

            if speed > 0
                dynamicPressure = 0.5 * rocketProperties.airDensity * speed^2;
                lateralVelocity = [velocity(1:2); 0];
                lateralSpeed    = norm(lateralVelocity);
                force           = -dynamicPressure * obj.referenceArea * obj.dragCoefficient * velocity / speed;

                if lateralSpeed > 0
                    angleOfAttack = atan2(lateralSpeed, velocity(3));
                    force         = force - dynamicPressure * obj.referenceArea * normalCoefficient ...
                                  * angleOfAttack * lateralVelocity / lateralSpeed;
                end
            end

            contribution = core.DynamicsContribution(force, zeros(3, 1), forceAt, ...
                obj.mass, obj.cg, obj.inertiaTensor);
        end
    end

    methods (Access = private)
        function [coefficient, centerOfPressure] = aerodynamics(obj, mach)
            beta             = sqrt(max(1 - mach^2, 0));
            finCoefficient   = obj.finCoefficientNumerator ...
                             / (1 + sqrt(1 + (beta * obj.finAspectTerm)^2));
            coefficient      = obj.noseCoefficient + finCoefficient;
            cp               = (obj.noseCoefficient * obj.noseCenterOfPressure ...
                                + finCoefficient * obj.finCenterOfPressure) / coefficient;
            centerOfPressure = [0; 0; -cp];
        end
    end
end
