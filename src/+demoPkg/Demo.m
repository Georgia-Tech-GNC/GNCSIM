
% Load motor thrust curve
motorFile = fullfile(fileparts(mfilename('fullpath')), 'AeroTech_G12ST.rse');
motorName = "Main";

% Optionally enable debugging mode (makes code a lot slower but can catch 
% bugs where components don't properly declare their IO)
core.isDebug(false);

% Create simulation
[context, integrator] = core.helpers.SimulationContextBuilder() ...
    ... % Add environmental components
    .addComponent(demoPkg.Gravity()) ...
    .addComponent(demoPkg.StandardAtmosphere()) ...
    ...
    ... % Add motor
    .addComponent(demoPkg.RockSimMotor(motorName, motorFile)) ...
    .addComponent(demoPkg.StaticMotor(motorName, [0; 0; -0.75], [1; 0; 0; 0])) ...
    ...
    ... % Add aero model
    .addComponent(demoPkg.Barrowman( ...
        Mass=0.95, CenterOfGravityFromNose=0.47, ...
        LongitudinalInertia=0.00144, LateralInertia=0.0424, Length=0.8255, ...
        NoseLength=0.2032, NoseShape="parabolic", NoseShapeParameter=1, ...
        Diameter=0.079, ...
        FinCount=4, FinRootChord=0.10, FinTipChord=0.081, FinSpan=0.1016, FinSweep=0.0179, ...
        DragCoefficient=0.617)) ...
    ...
    ... % Build
    .build();

% Visualize the configuration
visualizeDAG(context);

% Run simulation and plot
timeStep = 0.01;
time = 0:timeStep:15;
trajectory = zeros(3, numel(time));
% It's a pretty unstable rocket + the aero model isn't good at large AoA, so 
% it's fun to watch what happens lol.
launchAngle = 0.1; 
orientation = [cosd(launchAngle/2); 0; sind(launchAngle/2); 0];
state = core.State(zeros(3, 1), orientation);
trajectory(:, 1) = state.position;

for i = 2:numel(time)
    state = integrator.step(state, timeStep);
    trajectory(:, i) = state.position;
end
plotTrajectory(trajectory)

% -------------------------------------------------------------
% Vibecoded helper functions to plot some stuff v
function plotTrajectory(trajectory)
    figure;
    plot3(trajectory(1, :), trajectory(2, :), trajectory(3, :), ...
        "LineWidth", 1.5);
    hold on;
    plot3(trajectory(1, 1), trajectory(2, 1), trajectory(3, 1), ...
        "o", "MarkerFaceColor", "auto");
    plot3(trajectory(1, end), trajectory(2, end), trajectory(3, end), ...
        "x", "MarkerSize", 8, "LineWidth", 1.5);
    hold off;

    axis equal;
    grid on;
    view(3);
    xlabel("Global x (m)");
    ylabel("Global y (m)");
    zlabel("Global z (m)");
    title("Rocket trajectory");
    legend("Trajectory", "Start", "End", "Location", "best");
end

function visualizeDAG(context)
    % visualizeDAG Plot component dependencies with parallel edges combined
    graph    = context.componentGraph;
    endNodes = string(graph.Edges.EndNodes);
    [edgeGroups, sources, targets] = findgroups(endNodes(:, 1), endNodes(:, 2));
    edgeLabels = strings(numel(sources), 1);

    for group = 1:numel(sources)
        edges  = find(edgeGroups == group);
        labels = strings(numel(edges), 1);
        for i = 1:numel(edges)
            edge     = edges(i);
            metadata = graph.Edges.PropertyMetadata{edge};
            if isempty(metadata)
                labels(i) = contributionLabel(targets(group));
            else
                labels(i) = metadata.name;
            end
        end
        edgeLabels(group) = strjoin(unique(labels, "stable"), ", ");
    end

    nodeNames    = string(graph.Nodes.Name);
    displayGraph = digraph(sources, targets, [], nodeNames);
    edgeOrder    = findedge(displayGraph, sources, targets);
    plotLabels   = strings(numedges(displayGraph), 1);
    plotLabels(edgeOrder) = edgeLabels;
    figure;
    graphPlot = plot(displayGraph, "EdgeLabel", plotLabels, "LineWidth", 1.25);
    layout(graphPlot, "layered", "Direction", "right");
    axis off;
    title("Simulation component DAG");
end

function label = contributionLabel(target)
    % contributionLabel Describe an edge into an aggregate component
    if target == "MassAggregator"
        label = "mass contribution";
    else
        label = "wrench contribution";
    end
end
