classdef ValidatedRocketProperties < core.RocketProperties & matlab.mixin.indexing.RedefinesDot
    % ValidatedRocketProperties Tracks and validates property access.
    %   The debug implementation double checks which properties are read/written
    %   by each component. Note that this class is much, much slower than using
    %   the base RocketProperties class! Only use this class in debug mode.

    properties (Access = private)
        data             (1, 1) struct = struct()
        propertyMetadata (1, :) core.PropertyMetadata = core.PropertyMetadata.empty(1, 0)
        assignedNames    (1, :) string = string.empty(1, 0)
        readWhitelist    (1, :) string = string.empty(1, 0)
        writeList        (1, :) string = string.empty(1, 0)
    end

    methods
        function obj = ValidatedRocketProperties(propertyMetadatas)
            % ValidatedRocketProperties Construct a validated property container
            arguments
                propertyMetadatas core.PropertyMetadata
            end
            % Instead of adding the properties directly, add them to the an
            % internal struct. That was we can use the RedfinesDot mixin's callbacks
            % since the property accesses will be invalid
            obj@core.RocketProperties(core.PropertyMetadata.empty(1, 0));
            obj.propertyMetadata = reshape(propertyMetadatas, 1, []);
            for i = 1:numel(propertyMetadatas)
                propertyName = propertyMetadatas(i).name;
                assert(isvarname(propertyName) && ~isprop(obj, propertyName) ...
                    && ~ismethod(obj, propertyName), ...
                    "ValidatedRocketProperties:InvalidPropertyName", ...
                    "'%s' cannot be used as a rocket property name.", propertyName);
                assert(~isfield(obj.data, propertyName), ...
                    "ValidatedRocketProperties:DuplicateProperty", ...
                    "Property '%s' was declared more than once.", propertyName);
                obj.data.(propertyName) = [];
            end
        end

        function setInputWhitelist(obj, inputProperties)
            % setInputWhitelist Set the properties readable by the next component
            if isempty(inputProperties)
                obj.readWhitelist = string.empty(1, 0);
            else
                obj.readWhitelist = reshape([inputProperties.name], 1, []);
            end
        end

        function recentWrites = getWriteList(obj)
            % getWriteList Return and clear the recently written property names
            recentWrites = obj.writeList;
            obj.writeList = string.empty(1, 0);
        end
    end

    methods (Access = protected)
        function varargout = dotReference(obj, indexOp)
            % Validated that this field is valid and in the readlist.
            propertyName = string(indexOp(1).Name);
            assert(isfield(obj.data, propertyName), ...
                "ValidatedRocketProperties:UnknownProperty", ...
                "Property '%s' was not declared.", propertyName);
            assert(ismember(propertyName, obj.readWhitelist), ...
                "ValidatedRocketProperties:UndeclaredRead", ...
                "Property '%s' was not declared as an input.", propertyName);
            assert(ismember(propertyName, obj.assignedNames), ...
                "ValidatedRocketProperties:UnassignedRead", ...
                "Property '%s' was read before assignment.", propertyName);

            % Perform normal read
            value = obj.data.(propertyName);
            if numel(indexOp) > 1
                [varargout{1:nargout}] = value.(indexOp(2:end));
            else
                [varargout{1:nargout}] = value;
            end
        end

        function obj = dotAssign(obj, indexOp, varargin)
            % Validate that the field is declared and get the metadata info
            propertyName = string(indexOp(1).Name);
            assert(isfield(obj.data, propertyName), ...
                "ValidatedRocketProperties:UnknownProperty", ...
                "Property '%s' was not declared.", propertyName);
            metadataIndex = find([obj.propertyMetadata.name] == propertyName, 1);

            % Do normal index operations.
            if numel(indexOp) > 1
                value = obj.data.(propertyName);
                value.(indexOp(2:end)) = varargin{:};
            else
                value = varargin{1};
            end

            % Check that field type/shape matches what was expected.
            metadata = obj.propertyMetadata(metadataIndex);
            assert(isa(value, char(metadata.type)), ...
                "ValidatedRocketProperties:InvalidType", ...
                "Property '%s' must have type '%s'.", propertyName, metadata.type);
            assert(isequal(size(value), metadata.shape), ...
                "ValidatedRocketProperties:InvalidShape", ...
                "Property '%s' must have shape [%s].", propertyName, ...
                strjoin(string(metadata.shape), " "));

            % Perform write
            obj.data.(propertyName) = value;
            obj.assignedNames = core.helpers.ValidatedRocketProperties.addUnique( ...
                obj.assignedNames, propertyName);
            obj.writeList = core.helpers.ValidatedRocketProperties.addUnique( ...
                obj.writeList, propertyName);
        end

        function n = dotListLength(obj, indexOp, indexContext)
            % dotListLength Support chained comma-separated-list indexing
            n = listLength(obj.data, indexOp, indexContext);
        end
    end

    methods (Static, Access = private)
        function names = addUnique(names, name)
            if ~ismember(name, names)
                names(end + 1) = name;
            end
        end
    end
end
