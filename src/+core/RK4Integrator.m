classdef RK4Integrator < handle
    % Very quick-and-dirty RK4 implementation since I imagine y'all probably
    % have one that works better anyway.
    
    properties (SetAccess = private)
        context core.SimulationContext
    end

    methods
        function obj = RK4Integrator(context)
            arguments
                context (1, 1) core.SimulationContext
            end

            obj.context = context;
        end

        function nextState = step(obj, state, timeStep)
            arguments
                obj (1, 1) core.RK4Integrator
                state (1, 1) core.State
                timeStep (1, 1) double {mustBePositive}
            end

            obj.context.advance(state);
            vector      = state.toVector();
            k1          = obj.derivative(state);
            k2          = obj.derivative(core.State.fromVector(vector + timeStep * k1 / 2));
            k3          = obj.derivative(core.State.fromVector(vector + timeStep * k2 / 2));
            k4          = obj.derivative(core.State.fromVector(vector + timeStep * k3));

            vector      = vector + timeStep * (k1 + 2 * k2 + 2 * k3 + k4) / 6;
            nextState   = core.State.fromVector(vector);
        end
    end

    methods (Access = private)
        function derivative = derivative(obj, state)
            contribution = obj.context.step(state);
            mass    = contribution.mass;
            cg      = contribution.cg;
            inertia = contribution.inertiaTensor;
            omega   = state.omega;

            if core.isDebug()
                assert(mass > 0, "RK4Integrator:ZeroMass", "Components must contribute positive mass.");
            end

            angularAcceleration     = inertia \ (contribution.torqueAbout(cg) - cross(omega, inertia * omega));
            velocityDerivative      = contribution.force / mass - cross(angularAcceleration, cg) ... 
                                        - cross(omega, state.velocity + cross(omega, cg));
            quaternionDerivative    = core.RK4Integrator.quaternionDerivative(state.orientation, omega);
            derivative              = [ 
                state.bodyToGlobal(state.velocity); 
                quaternionDerivative; 
                velocityDerivative; 
                angularAcceleration;
                1
            ];
        end
    end

    methods (Static, Access = private)
        function derivative = quaternionDerivative(quaternion, omega)
            scalar      = quaternion(1);
            imaginary   = quaternion(2:4);
            derivative  = 0.5 * [-dot(imaginary, omega); scalar * omega + cross(imaginary, omega)];
        end
    end
end
