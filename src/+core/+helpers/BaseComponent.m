classdef (Abstract) BaseComponent < core.Component
    % BaseComponent Implements component metadata accessors.
    %   Subclasses must set the name property. Additionally, Subclasses can 
    %   declare inputs and outputs in their constructors with addInput() and 
    %   addOutput(), and set providesForce or providesMass when applicable.

    properties (Access = protected)
        inputProperties  (1, :) core.PropertyMetadata = core.PropertyMetadata.empty(1, 0)
        outputProperties (1, :) core.PropertyMetadata = core.PropertyMetadata.empty(1, 0)
        providesForce    (1, 1) logical = false
        providesMass     (1, 1) logical = false
        name             (1, 1) string
    end

    methods (Sealed, Access = protected)
        function addInput(obj, input)
            % addInput Declare a property read by step()
            obj.inputProperties(end + 1) = input;
        end

        function addOutput(obj, output)
            % addOutput Declare a property written by step()
            obj.outputProperties(end + 1) = output;
        end
    end

    methods (Sealed)
        function propertyMetadata = getInputProperties(obj)
            % getInputProperties Return properties read by step()
            propertyMetadata = obj.inputProperties;
        end

        function propertyMetadata = getOutputProperties(obj)
            % getOutputProperties Return properties written by step()
            propertyMetadata = obj.outputProperties;
        end

        function [providesForce, providesMass] = getOutputContributions(obj)
            % getOutputContributions Return the declared dynamics contributions
            providesForce = obj.providesForce;
            providesMass  = obj.providesMass;
        end

        function name = getName(obj)
            % getName Returns the human-readable name of this component
            name = obj.name;
        end
    end
end
