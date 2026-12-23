classdef RocketProperties < matlab.mixin.Copyable & dynamicprops
    % RocketProperties Stores the properties shared between components.
    %   Each supplied PropertyMetadata adds a public dynamic property. Values
    %   can then be read and written using ordinary dot notation. See
    %   core.helpers.ValidatedRocketProperties for the debug implementation.

    methods
        function obj = RocketProperties(propertyMetadatas)
            % RocketProperties Construct a container with the declared properties
            arguments
                propertyMetadatas core.PropertyMetadata
            end

            for i = 1:numel(propertyMetadatas)
                dynamicProperty = obj.addprop(propertyMetadatas(i).name);
                dynamicProperty.NonCopyable = false;
            end
        end
    end
end
