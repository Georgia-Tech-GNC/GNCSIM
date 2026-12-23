function state = isDebug(debugState)
    % isDebug Get or set the global debug state
    %   Use isDebug(true) or isDebug(false) to enable or disable debug mode.
    %   Calling isDebug() without an input returns the current state.
    arguments
        debugState (1, 1) logical = false
    end

    persistent debugFlag
    if isempty(debugFlag)
        debugFlag = false;
    end
    if nargin > 0
        debugFlag = debugState;
    end
    state = debugFlag;
end
