classdef DynamicsContribution
    % DynamicsContribution Represents force, torque, and mass on the rocket.
    %
    %   DynamicsContribution Properties:
    %       force         - body-frame force applied at point
    %       torque        - body-frame torque applied at point
    %       point         - body-frame application point relative to the nose tip
    %       mass          - component mass
    %       cg            - body-frame center of gravity relative to the nose tip
    %       inertiaTensor - body-frame inertia tensor about cg
    %
    %   DynamicsContribution Methods:
    %       torqueAbout       - calculate torque about a given point
    %       plus              - combine two dynamics contributions
    %       fromForce         - construct a force contribution
    %       fromTorque        - construct a torque contribution
    %       fromWrench        - construct a force and torque contribution
    %       fromMass          - construct a mass contribution
    %       fromWrenchAndMass - construct a force, torque, and mass contribution

    properties (SetAccess = private)
        force         (3, 1) double = zeros(3, 1)
        torque        (3, 1) double = zeros(3, 1)
        point         (3, 1) double = zeros(3, 1)
        mass          (1, 1) double = 0
        cg            (3, 1) double = zeros(3, 1)
        inertiaTensor (3, 3) double = zeros(3)
    end

    methods
        function obj = DynamicsContribution(force, torque, point, mass, cg, inertiaTensor)
            % DynamicsContribution Construct a dynamics contribution
            %
            %   Inputs:
            %       force         - body-frame force applied at point
            %       torque        - body-frame torque applied at point
            %       point         - body-frame application point from the nose tip
            %       mass          - component mass
            %       cg            - body-frame center of gravity from the nose tip
            %       inertiaTensor - body-frame inertia tensor about cg
            arguments
                force         (3, 1) double = zeros(3, 1)
                torque        (3, 1) double = zeros(3, 1)
                point         (3, 1) double = zeros(3, 1)
                mass          (1, 1) double {mustBeNonnegative} = 0
                cg            (3, 1) double = zeros(3, 1)
                inertiaTensor (3, 3) double = zeros(3)
            end

            obj.force         = force;
            obj.torque        = torque;
            obj.point         = point;
            obj.mass          = mass;
            obj.cg            = cg;
            obj.inertiaTensor = inertiaTensor;
        end

        function result = providesForce(obj)
            % providesForce Returns true if this object has a non-zero force or
            %   torque contribution, and false otherwise.
            result = any(abs(obj.force) > 1e-8, 'all') || any(abs(obj.torque) > 1e-8, 'all');
        end

        function result = providesMass(obj)
            % providesMass Returns true if this object provides a non-zero mass
            %   of inertia
            result = abs(obj.mass) > 1e-8 || any(abs(obj.inertiaTensor) > 1e-8, 'all');
        end

        function torque = torqueAbout(obj, point)
            % torqueAbout Calculate the total torque about a body-frame point
            %   Includes the specified torque and the moment produced by force.
            arguments
                obj   (1, 1) core.DynamicsContribution
                point (3, 1) double
            end
            torque = obj.torque + cross(obj.point - point, obj.force);
        end

        function result = plus(left, right)
            % plus Combine two dynamics contributions
            %   Forces and torques are combined at the body-frame origin. Mass
            %   properties are combined about the resulting center of gravity.
            arguments
                left  (1, 1) core.DynamicsContribution
                right (1, 1) core.DynamicsContribution
            end

            combinedMass = left.mass + right.mass;
            if combinedMass > 0
                combinedCG = (left.mass*left.cg + right.mass*right.cg) / combinedMass;
            else
                combinedCG = zeros(3, 1);
            end
            origin          = zeros(3, 1);
            combinedForce   = left.force                    + right.force;
            combinedTorque  = left.torqueAbout(origin)      + right.torqueAbout(origin);
            combinedInertia = left.inertiaAbout(combinedCG) + right.inertiaAbout(combinedCG);

            result = core.DynamicsContribution(combinedForce, combinedTorque, ...
                     origin, combinedMass, combinedCG, combinedInertia);
        end
    end

    methods (Static)
        function obj = fromForce(force, point)
            % fromForce Constructor from a force contribution at a body-frame point
            arguments
                force (3, 1) double
                point (3, 1) double = zeros(3, 1)
            end
            obj = core.DynamicsContribution(force, zeros(3, 1), point);
        end

        function obj = fromTorque(torque)
            % fromTorque Constructor from a pure body-frame torque contribution
            arguments
                torque (3, 1) double
            end
            obj = core.DynamicsContribution(zeros(3, 1), torque);
        end

        function obj = fromWrench(force, torque, point)
            % fromWrench Constructor from a force and torque at a body-frame point
            arguments
                force  (3, 1) double
                torque (3, 1) double
                point  (3, 1) double = zeros(3, 1)
            end
            obj = core.DynamicsContribution(force, torque, point);
        end

        function obj = fromMass(mass, cg, principalMoments)
            % fromMass Constructor from a mass with principal moments about its cg
            arguments
                mass             (1, 1) double
                cg               (3, 1) double
                principalMoments (3, 1) double
            end
            obj = core.DynamicsContribution(zeros(3, 1), zeros(3, 1), ...
                zeros(3, 1), mass, cg, diag(principalMoments));
        end

        function obj = fromWrenchAndMass(force, torque, point, mass, cg, principalMoments)
            % fromWrenchAndMass Constructor from a wrench and principal mass properties
            arguments
                force            (3, 1) double
                torque           (3, 1) double
                point            (3, 1) double
                mass             (1, 1) double
                cg               (3, 1) double
                principalMoments (3, 1) double
            end
            obj = core.DynamicsContribution(force, torque, point, mass, cg, diag(principalMoments));
        end
    end

    methods (Access = private)
        function inertiaTensor = inertiaAbout(obj, point)
            % inertiaAbout Apply the parallel-axis theorem at a given point
            offset        = obj.cg - point;
            inertiaTensor = obj.inertiaTensor + obj.mass ...
                * ((offset' * offset) * eye(3) - offset * offset');
        end
    end
end
