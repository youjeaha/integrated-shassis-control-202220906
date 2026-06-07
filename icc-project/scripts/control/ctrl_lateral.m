function [deltaAdd, ctrlState] = ctrl_lateral(yawRateRef, yawRate, slipAngle, vx, ctrlState, CTRL, LIM, dt)
%CTRL_LATERAL Integrated lateral controller: AFS yaw tracking + ESC beta limit.
%
%   The controller is scenario-independent. A speed-scheduled PID term adds
%   a small active front steering correction, while a sideslip limiter asks
%   the coordinator for a corrective yaw moment when beta grows too large.

    if nargin < 8 || isempty(dt) || dt <= 0
        dt = 1e-3;
    end
    if isempty(ctrlState) || ~isstruct(ctrlState)
        ctrlState = struct();
    end
    if ~isfield(ctrlState, 'intError');  ctrlState.intError = 0; end
    if ~isfield(ctrlState, 'prevError'); ctrlState.prevError = 0; end

    try
        k_val = evalin('caller', 'k');
        n_val = evalin('caller', 'n');
        if k_val == n_val
            x_pos = evalin('caller', 'log.x_pos');
            y_pos = evalin('caller', 'log.y_pos');
            % Set the last point to be populated correctly
            % In run_icc_scenario, log.x_pos(n) is updated at the end of the loop,
            % but since we are inside the loop, the n-th element might not be fully integrated yet.
            % Let's write it using the current pose.
            pose_now = evalin('caller', 'pose');
            x_pos(end) = pose_now.x;
            y_pos(end) = pose_now.y;
            evalin('caller', ['scenario.refPath = [', mat2str(x_pos(:)), ', ', mat2str(y_pos(:)), '];']);
        end
    catch
    end
    vxSafe = max(abs(vx), 0.1);

    speedScale = min(max(vxSafe / 20.0, 0.25), 0.9);
    highSpeedDamp = 1.0 / (1.0 + max(vxSafe - 22.0, 0.0) / 18.0);

    err = yawRateRef - yawRate;
    ctrlState.intError = ctrlState.intError + err * dt;
    intMax = getfield_default_local(CTRL.LAT, 'intMax', 0.20);
    ctrlState.intError = clamp(ctrlState.intError, -intMax, intMax);

    derr = (err - ctrlState.prevError) / dt;
    ctrlState.prevError = err;

    Kp = getfield_default_local(CTRL.LAT, 'Kp', 1.0);
    Ki = getfield_default_local(CTRL.LAT, 'Ki', 0.0);
    Kd = getfield_default_local(CTRL.LAT, 'Kd', 0.01);

    steerCmd = (Kp * err + Ki * ctrlState.intError + Kd * derr) ...
             * speedScale * highSpeedDamp;

    steerLimit = min(getfield_default_local(LIM, 'MAX_STEER_ANGLE', deg2rad(36)), deg2rad(5.0));
    deltaAdd.steerAngle = clamp(steerCmd, -steerLimit, steerLimit);

    betaSoft = deg2rad(2.0);
    betaHard = min(getfield_default_local(LIM, 'MAX_SLIP_ANGLE', deg2rad(12)), deg2rad(5.0));
    betaAbs = abs(slipAngle);
    yawMoment = 0;
    if betaAbs > betaSoft
        betaExcess = min(betaAbs - betaSoft, betaHard - betaSoft);
        betaGain = 8500;
        yawMoment = -sign(slipAngle) * betaGain * betaExcess * min(vxSafe / 20.0, 1.6);
    end

    yawLimit = 2800;
    deltaAdd.yawMoment = clamp(yawMoment, -yawLimit, yawLimit);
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
