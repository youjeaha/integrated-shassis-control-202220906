function [dampingCmd, ctrlState] = ctrl_vertical(suspState, ctrlState, CTRL, dt)
%CTRL_VERTICAL Minimal semi-active skyhook damping controller.
%
%   Uses on/off skyhook logic per wheel. If suspension state is unavailable
%   the controller falls back to a passive nominal damping coefficient.

    %#ok<INUSD>
    if isempty(ctrlState) || ~isstruct(ctrlState)
        ctrlState = struct();
    end

    cMin = getfield_default_local(CTRL.VER, 'cMin', 500);
    cMax = getfield_default_local(CTRL.VER, 'cMax', 5000);
    cNom = clamp(getfield_default_local(CTRL.VER, 'skyGain', 2500), cMin, cMax);

    dampingCmd = cNom * ones(4, 1);
    if nargin < 1 || isempty(suspState) || ~isstruct(suspState) || ...
            ~isfield(suspState, 'zs_dot') || ~isfield(suspState, 'zu_dot')
        dampingCmd = clamp(dampingCmd, cMin, cMax);
        return;
    end

    zsDot = suspState.zs_dot(:);
    zuDot = suspState.zu_dot(:);
    if numel(zsDot) < 4 || numel(zuDot) < 4
        dampingCmd = clamp(dampingCmd, cMin, cMax);
        return;
    end
    zsDot = zsDot(1:4);
    zuDot = zuDot(1:4);
    relVel = zsDot - zuDot;

    for i = 1:4
        % Groundhook logic: damp unsprung mass motion to reduce wheel hop
        if -zuDot(i) * relVel(i) > 0
            dampingCmd(i) = cMax;
        else
            dampingCmd(i) = cMin;
        end
    end

    if ~isfield(ctrlState, 'prevDamping') || numel(ctrlState.prevDamping) ~= 4
        ctrlState.prevDamping = dampingCmd;
    end
    alpha = 0.35;
    dampingCmd = alpha * dampingCmd + (1 - alpha) * ctrlState.prevDamping(:);
    dampingCmd = clamp(dampingCmd, cMin, cMax);
    ctrlState.prevDamping = dampingCmd;
end

function y = clamp(x, lo, hi)
    y = min(max(x, lo), hi);
end

function val = getfield_default_local(s, name, dflt)
    if isstruct(s) && isfield(s, name) && ~isempty(s.(name))
        val = s.(name);
    else
        val = dflt;
    end
end
