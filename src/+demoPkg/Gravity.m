classdef Gravity < core.helpers.BaseComponent
    % Gravity Applies gravity at the rocket's center of mass.

    methods
        function obj = Gravity()
            % Gravity Construct the gravity component
            obj.name          = "Gravity";
            obj.providesForce = true;
            obj.addInput(core.PropertyMetadata("mass", "double", [1, 1]));
            obj.addInput(core.PropertyMetadata("cg",   "double", [3, 1]));
        end

        function contribution = step(~, rocketState, rocketProperties)
            % step Return the gravity force in body coordinates
            force        = rocketState.globalToBody([0; 0; -9.80665 * rocketProperties.mass]);
            contribution = core.DynamicsContribution.fromForce(force, rocketProperties.cg);
        end
    end
end
