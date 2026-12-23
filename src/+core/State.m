classdef State
    % State Represents the global 6DOF pose and body-frame velocities.
    %   The state also includes the current simulator time. The global pose is
    %   defined by the position and orientation of the nose tip, with the origin
    %   at its launch position and the global +z axis pointing up. The body frame
    %   also originates at the nose tip, with +z pointing forward along the
    %   rocket's longitudinal axis. Quaternions are scalar-first.
    %
    %   State Properties:
    %       position    - global position of the nose tip
    %       orientation - body-to-global attitude quaternion
    %       velocity    - body-frame linear velocity of the nose tip
    %       omega       - body-frame angular velocity of the rocket
    %       time        - current simulator time in seconds since launch
    %
    %   State Methods:
    %       State        - construct a rocket state
    %       toVector     - express the state as a column vector
    %       bodyToGlobal - rotate a body-frame vector into the global frame
    %       globalToBody - rotate a global-frame vector into the body frame
    %       fromVector   - construct a state from a column vector

    properties (SetAccess = private)
        position    (3, 1) double = zeros(3, 1)
        orientation (4, 1) double = [1; 0; 0; 0]
        velocity    (3, 1) double = zeros(3, 1)
        omega       (3, 1) double = zeros(3, 1)
        time        (1, 1) double = 0
    end

    methods
        function obj = State(position, orientation, velocity, omega, time)
            % State Construct a rocket state
            %
            %   Inputs:
            %       position    - global position of the nose tip
            %       orientation - body-to-global attitude quaternion
            %       velocity    - body-frame linear velocity of the nose tip
            %       omega       - body-frame angular velocity of the rocket
            %       time        - simulator time in seconds since launch
            arguments
                position    (3, 1) double {mustBeReal} = zeros(3, 1)
                orientation (4, 1) double {mustBeReal} = [1; 0; 0; 0]
                velocity    (3, 1) double {mustBeReal} = zeros(3, 1)
                omega       (3, 1) double {mustBeReal} = zeros(3, 1)
                time        (1, 1) double {mustBeReal} = 0
            end

            magnitude = norm(orientation);
            if core.isDebug()
                assert(isfinite(magnitude) && magnitude > 0, ...
                    "State:InvalidOrientation", ...
                    "Orientation must be a finite, nonzero quaternion.");
                values = [position; velocity; omega; time];
                assert(all(isfinite(values)), "State:NonfiniteValue", ...
                    "State values must be finite.");
            end
            obj.position    = position;
            obj.orientation = orientation / magnitude;
            obj.velocity    = velocity;
            obj.omega       = omega;
            obj.time        = time;
        end

        function stateVector = toVector(obj)
            % toVector Express the rocket state as a 14-element column vector
            %   See State.fromVector() for the reverse operation.
            stateVector = [obj.position; obj.orientation; obj.velocity; ...
                           obj.omega; obj.time];
        end

        function v = bodyToGlobal(obj, v)
            % bodyToGlobal Rotate a body-frame vector into the global frame
            arguments
                obj (1, 1) core.State
                v   (3, 1) double {mustBeReal}
            end
            v = core.State.rotate(obj.orientation, v);
        end

        function v = globalToBody(obj, v)
            % globalToBody Rotate a global-frame vector into the body frame
            arguments
                obj (1, 1) core.State
                v   (3, 1) double {mustBeReal}
            end
            conjugate = [obj.orientation(1); -obj.orientation(2:4)];
            v = core.State.rotate(conjugate, v);
        end
    end

    methods (Static)
        function obj = fromVector(stateVector)
            % fromVector Construct a rocket state from a 14-element column vector
            %   See State.toVector() for the reverse operation.
            arguments
                stateVector (14, 1) double
            end
            obj = core.State(stateVector(1:3), stateVector(4:7), ...
                             stateVector(8:10), stateVector(11:13), ...
                             stateVector(14));
        end
    end

    methods (Static, Access = private)
        function rotated = rotate(quaternion, vector)
            % rotate Utility method to rotate a vector by a quaternion.
            scalar    = quaternion(1);
            imaginary = quaternion(2:4);
            rotated   = vector + 2 * cross(imaginary, ...
                cross(imaginary, vector) + scalar * vector);
        end
    end
end
