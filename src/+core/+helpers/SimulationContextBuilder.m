
classdef SimulationContextBuilder < handle
    properties (Access = private)
        components (1, :) core.Component = core.Component.empty(1, 0);
    end

    methods (Access = public)
        function obj = addComponent(obj, component)
            arguments
                obj       (1, 1) core.helpers.SimulationContextBuilder
                component (1, 1) core.Component
            end
            obj.components(end + 1) = component;
        end

        function [context, integrator] = build(obj)
            context = core.SimulationContext(obj.components);
            integrator = core.RK4Integrator(context);
        end
    end
end