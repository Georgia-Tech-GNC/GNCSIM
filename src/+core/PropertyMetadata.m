classdef PropertyMetadata
    % PropertyMetadata Describes a shared rocket property.
    %
    %   PropertyMetadata Properties:
    %       name  - property name
    %       type  - expected MATLAB class
    %       shape - expected array size

    properties (SetAccess = private)
        name  (1, 1) string
        type  (1, 1) string
        shape (1, :) double
    end

    methods
        function obj = PropertyMetadata(name, type, shape)
            % PropertyMetadata Construct a property description
            arguments
                name  (1, 1) string
                type  (1, 1) string
                shape (1, :) double
            end

            obj.name  = name;
            obj.type  = type;
            obj.shape = shape;
        end
    end
end
