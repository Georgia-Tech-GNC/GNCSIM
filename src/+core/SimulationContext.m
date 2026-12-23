classdef SimulationContext < handle
    % SimulationContext Manages and steps simulation components.
    %   Components are stored in dependency order and share a common rocket
    %   property container. Note that the simulation context also provides
    %   for the Aggregate mass and force property components. Despite being 
    %   listed as components, both calculations require omniscient knowledge of 
    %   all other component outputs and are therefore handled by this class
    %   directly. This allows for components to refer to the aggregate properties  
    %   mass, force, torque, cg, and inertiaTensor directly. For obvious reasons, 
    %   a component that requires "mass" as input cannot provide a mass, and 
    %   similarly for the rest.
    %
    %   SimulationContext Properties:
    %       componentGraph   - topologically sorted component dependency graph
    %       rocketProperties - properties shared between simulation components
    %
    %   SimulationContext Methods:
    %       SimulationContext - construct a context from a component collection
    %       step              - evaluate components for a rocket state
    %       advance           - prepare components for a new integration timestep

    properties (GetAccess = public, SetAccess = immutable)
        componentGraph (1, 1) digraph
    end

    properties (Access = private)
        rocketProperties core.RocketProperties
    end

    methods
        function obj = SimulationContext(components)
            % SimulationContext Construct a context from a component collection
            %   Validates and sorts the component dependency graph, then creates
            %   the shared property container used during step().
            arguments
                components core.Component
            end
            components = components(:);

            % Create sorted graph of components and dependencies
            [componentGraph, propertyMetadata] = buildComponentGraph(components);
            assert(isdag(componentGraph), "SimulationContext:CyclicDependency", ...
                "Component dependencies must not contain a cycle.");
            [~, obj.componentGraph] = toposort(componentGraph);

            % Create internal rocketProperties
            if core.isDebug()
                obj.rocketProperties = core.helpers.ValidatedRocketProperties(propertyMetadata);
            else
                obj.rocketProperties = core.RocketProperties(propertyMetadata);
            end
        end

        function contribution = step(obj, state)
            % step Evaluate every component for the supplied rocket state
            %   Returns the combined force, torque, and mass contribution from
            %   all components
            arguments
                obj   (1, 1) core.SimulationContext
                state (1, 1) core.State
            end
            contribution = core.DynamicsContribution();
            debugMode    = core.isDebug();

            for nodeIdx = 1:numnodes(obj.componentGraph)
                component = obj.componentGraph.Nodes.Component(nodeIdx);
                name      = component.getName();

                % Handle "special" components that calculate current mass/force
                if name == "MassAggregator"
                    setMassProperties(obj.rocketProperties, contribution);
                    if debugMode
                        obj.rocketProperties.getWriteList();
                    end
                    continue
                elseif name == "ForceAggregator"
                    setForceProperties(obj.rocketProperties, contribution);
                    if debugMode
                        obj.rocketProperties.getWriteList();
                    end
                    continue
                end
                
                % Prevent reads to unregisted properties
                if debugMode
                    obj.rocketProperties.setInputWhitelist(component.getInputProperties());
                end

                % Step component
                nextContribution = component.step(state, obj.rocketProperties);
                contribution = contribution + nextContribution;

                % Prevent writes to unregistered properties
                if debugMode
                    assertOutputsWritten(component, obj.rocketProperties);
                    assertContributionMatches(component, nextContribution);
                end
            end
        end

        function advance(obj, state)
            % advance Prepare every component for a new integration timestep
            %   Calls advance() on all components
            arguments
                obj   (1, 1) core.SimulationContext
                state (1, 1) core.State
            end
            for nodeIdx = 1:numnodes(obj.componentGraph)
                component = obj.componentGraph.Nodes.Component(nodeIdx);
                component.advance(state);
            end
        end
    end
end

function setMassProperties(rocketProperties, contribution)
    % setMassProperties Publish the current aggregate mass properties
    rocketProperties.mass          = contribution.mass;
    rocketProperties.cg            = contribution.cg;
    rocketProperties.inertiaTensor = contribution.inertiaTensor;
end

function setForceProperties(rocketProperties, contribution)
    % setForceProperties Publish the current aggregate wrench at the origin
    origin                  = zeros(3, 1);
    rocketProperties.force  = contribution.force;
    rocketProperties.torque = contribution.torqueAbout(origin);
end

function assertOutputsWritten(component, rocketProperties)
    % assertOutputsWritten Ensure a component wrote exactly its declared outputs
    outputs       = component.getOutputProperties();
    expectedNames = string.empty(1, 0);
    if ~isempty(outputs)
        expectedNames = [outputs.name];
    end
    writtenNames = rocketProperties.getWriteList();
    missingNames = setdiff(expectedNames, writtenNames);
    extraNames   = setdiff(writtenNames, expectedNames);

    assert(isempty(missingNames), "SimulationContext:UnassignedOutput", ...
        "Component '%s' did not assign property '%s'.", ...
        component.getName(), strjoin(missingNames, "', '"));
    assert(isempty(extraNames), "SimulationContext:UndeclaredOutput", ...
        "Component '%s' assigned undeclared property '%s'.", ...
        component.getName(), strjoin(extraNames, "', '"));
end

function assertContributionMatches(component, contribution)
    % assertContributionMatches Ensure contributions agree with declarations
    [providesForce, providesMass] = component.getOutputContributions();

    assert(providesForce || ~contribution.providesForce(), ...
        "SimulationContext:UndeclaredForce", ...
        "Component '%s' returned an undeclared force or torque.", component.getName());
    assert(providesMass || ~contribution.providesMass(), ...
        "SimulationContext:UndeclaredMass", ...
        "Component '%s' returned undeclared mass properties.", component.getName());
end


function [graph, propertyMetadata] = buildComponentGraph(components)
    % buildComponentGraph Build the component dependency graph
    %   Nodes retain their component objects. Edges retain copies of the
    %   property declarations that create each dependency.

    % Create list of all component vertices in the digraph
    massAggregator  = core.helpers.DummyComponent("MassAggregator");
    forceAggregator = core.helpers.DummyComponent("ForceAggregator");
    allComponents   = [components; massAggregator; forceAggregator];
    vertexTable     = createVertexTable(allComponents);

    % Map properties to producers
    [propertyProducers, metadataByName] = getPropertyProducers(components);

    % Create the edge table
    edgeTable = buildEdgeTable(components, propertyProducers, metadataByName);

    % Return digraph and property metadata
    metadata         = struct2cell(metadataByName);
    propertyMetadata = [metadata{:}];
    graph            = digraph(edgeTable, vertexTable);
end

function vertexTable = createVertexTable(components)
    % createVertexTable Create graph vertices for the supplied components
    %   Returns a node table containing each component's unique, nonempty name
    %   and a reference to the component object.
    componentNames = strings(numel(components), 1);
    for i = 1:numel(components)
        componentNames(i) = components(i).getName();
    end

    assert(all(~ismissing(componentNames) & strlength(componentNames) > 0), ...
        "SimulationContext:InvalidComponentName", "Component names must be nonempty strings.");
    assert(numel(unique(componentNames)) == numel(componentNames), ...
        "SimulationContext:DuplicateComponentName", "Component names must be unique.");

    vertexTable = table(componentNames, components, ...
        VariableNames=["Name", "Component"]);
end

function [propertyProducers, propertyMetadata] = getPropertyProducers(components)
    % getPropertyProducers Map shared properties to their producing components
    %   Returns producer names and metadata indexed by property name. Aggregate
    %   properties are added automatically, do not include the aggregate dummy 
    %   components in the provided parameter list.
    propertyProducers = struct();
    propertyMetadata  = struct();

    % Add properties produced by aggregate metrics
    propertyMetadata.mass          = core.PropertyMetadata("mass", "double", [1, 1]);
    propertyMetadata.cg            = core.PropertyMetadata("cg", "double", [3, 1]);
    propertyMetadata.inertiaTensor = core.PropertyMetadata("inertiaTensor", "double", [3, 3]);
    propertyMetadata.force         = core.PropertyMetadata("force", "double", [3, 1]);
    propertyMetadata.torque        = core.PropertyMetadata("torque", "double", [3, 1]);
    for massProperty = ["mass" "cg" "inertiaTensor"]
        propertyProducers.(massProperty) = "MassAggregator";
    end
    for forceProperty = ["force" "torque"]
        propertyProducers.(forceProperty) = "ForceAggregator";
    end

    % Add all other properties
    for i = 1:numel(components)
        component = components(i);
        outputs   = component.getOutputProperties();
        for output = outputs
            assert(~isfield(propertyProducers, output.name), ...
                "SimulationContext:DuplicateOutput", ...
                "Property '%s' is produced by multiple components.", output.name);
            propertyProducers.(output.name) = component.getName();
            propertyMetadata.(output.name)  = output;
        end
    end
end

function edgeTable = buildEdgeTable(components, propertyProducers, propertyMetadata)
    % buildEdgeTable Create graph edges for component dependencies
    %   Each property input creates an edge from its producer to its consumer
    %   and retains the input metadata. Force and mass contributors also receive
    %   edges to their respective aggregate components.
    endNodes           = strings(0, 2);
    dependencyMetadata = cell(0, 1);

    % Add edges between standard dependencies
    for i = 1:numel(components)
        component = components(i);
        for input = component.getInputProperties()
            assert(isfield(propertyProducers, input.name), ...
                "SimulationContext:MissingInput", ...
                "No component produces required property '%s'.", input.name);
            output = propertyMetadata.(input.name);
            assert(input.type == output.type, "SimulationContext:TypeConflict", ...
                "Property '%s' has conflicting types.", input.name);
            assert(isequal(input.shape, output.shape), ...
                "SimulationContext:ShapeConflict", ...
                "Property '%s' has conflicting shapes.", input.name);

            endNodes(end + 1, :) = [propertyProducers.(input.name), component.getName()]; %#ok<AGROW>
            dependencyMetadata{end + 1, 1} = input; %#ok<AGROW>
        end
    end

    % Add dependencies on aggregate components
    noMetadata = core.PropertyMetadata.empty(1, 0);
    for i = 1:numel(components)
        componentName                 = components(i).getName();
        [providesForce, providesMass] = components(i).getOutputContributions();
        if providesMass
            endNodes(end + 1, :)           = [componentName, propertyProducers.mass]; %#ok<AGROW>
            dependencyMetadata{end + 1, 1} = noMetadata;                             %#ok<AGROW>
        end
        if providesForce
            endNodes(end + 1, :)           = [componentName, propertyProducers.force]; %#ok<AGROW>
            dependencyMetadata{end + 1, 1} = noMetadata;                              %#ok<AGROW>
        end
    end

    % Return constructed edge table
    edgeTable = table(endNodes, dependencyMetadata, ...
        VariableNames=["EndNodes", "PropertyMetadata"]);
end
