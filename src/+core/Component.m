classdef (Abstract) Component < handle & matlab.mixin.Heterogeneous
    % Component Represents some abstract "part" of the rocket.
    %   This class is the abstract interface inherited by all components that
    %   consume or produce rocket properties and optionally contribute force,
    %   torque, or mass to the rocket.
    %
    %   Component Methods:
    %       getInputProperties     - list of required properties to run step()
    %       getOutputProperties    - list of properties produced by step()
    %       getOutputContributions - declare force and mass contributions
    %       getName                - get the human-readable component name
    %       step                   - calculates properties and contributions
    %       advance                - prepare class for next integration timestep

    methods (Abstract)
        % getInputProperties Returns a list of properties required by step()
        %   Returns the name, type, and shape of each property.
        propertyMetadata = getInputProperties(obj)

        % getName Returns the human-readable name of this component
        name = getName(obj)

        % getOutputProperties Returns a list of properties written by step()
        %   Returns the name, type, and shape of each property.
        propertyMetadata = getOutputProperties(obj)

        % getOutputContributions States whether step() provides force or mass
        %
        %   Outputs:
        %       providesForce (logical) - step() may return a force or torque
        %       providesMass  (logical) - step() may return mass or inertia
        [providesForce, providesMass] = getOutputContributions(obj)

        % step Calculates properties and a contribution from the current state
        %   This method must only read the properties stated by getInputProperties
        %   and will always write exactly the properties stated by 
        %   getOutputProperties. It is not guaranteed that timesteps are unique
        %   or monotonically increasing (this is up to the solver implementation).
        %   However, it is guaranteed that advance() will be called at the start
        %   of each new timestep, and that subsequent step() calls will be at a 
        %   timestep within that and the next advance() call's timestep (inclusive).
        %   This method should generally be stateless. Use advance() for state
        %   updates.
        %
        %   Inputs:
        %       rocketState      - current global 6DOF pose and body-frame
        %                          linear and angular velocities of the rocket, 
        %                          along with the current simulator time
        %       rocketProperties - additional miscellaneous rocket properties.
        %                          This method will only read properties 
        %                          specified by getInputProperties() and will
        %                          write exactly the properties specified by
        %                          getOutputProperties()
        %
        %   Outputs:
        %       contribution - the force, torque, and mass contributed by this
        %                      component at this timestep. If the providesForce
        %                      or providesMass return values of
        %                      getOutputContributions() are false, then the
        %                      returned force/torque or mass must be zero,
        %                      respectively.
        contribution = step(obj, rocketState, rocketProperties)
    end

    methods
        % advance Optional method used to handle persistent state information.
        %   advance() must be called at the start of each new solver timestep,
        %   and subsequent step() calls must be at a time between that and the
        %   next advance() call's timestep (inclusive).
        %
        %   Inputs:
        %       rocketState - current global 6DOF pose and body-frame linear and
        %                     angular velocities of the rocket, along with the 
        %                     current simulator time. Unlike step(), its time
        %                     must increase monotonically between calls.
        function advance(obj, rocketState) %#ok<INUSD>
        end
    end
end
