classdef DummyComponent < core.helpers.BaseComponent
    % Simple Component implementation that performs a no-op

    methods
        function obj = DummyComponent(name) 
            obj@core.helpers.BaseComponent();
            obj.name = name;
        end

        function contribution = step(~, ~, ~)
            contribution = core.DynamicsContribution();
        end
    end
end
