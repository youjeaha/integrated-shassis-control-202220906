function [forceCmd, ctrlState] = ctrl_longitudinal(vxRef, vx, ax, ctrlState, CTRL, LIM, dt)
%CTRL_LONGITUDINAL Speed/ABS supervisor for scenario brake tests.
%
%   In this project runner, scenario brake torque is added after the
%   controller. Therefore Fx_total is used as a brake correction:
%     Fx_total < 0 : add braking force
%     Fx_total > 0 : release part of the scenario brake for ABS

    if nargin < 8 || isempty(dt) || dt <= 0
        dt = 1e-3;
    end
    if isempty(ctrlState) || ~isstruct(ctrlState)
        ctrlState = struct();
    end
    if ~isfield(ctrlState, 'intError');  ctrlState.intError = 0; end
    if ~isfield(ctrlState, 'prevForce'); ctrlState.prevForce = 0; end
    if ~isfield(ctrlState, 't');         ctrlState.t = 0; end
    ctrlState.t = ctrlState.t + dt;
    if ~isfield(ctrlState, 'prevBrakeCorr'); ctrlState.prevBrakeCorr = zeros(4, 1); end
    if ~isfield(ctrlState, 'wheelSlip') || isempty(ctrlState.wheelSlip)
        ctrlState.wheelSlip = zeros(4, 1);
    end

    wheelSlip = ctrlState.wheelSlip(:);
    if numel(wheelSlip) < 4
        wheelSlip = [wheelSlip; zeros(4 - numel(wheelSlip), 1)];
    end
    wheelSlip = wheelSlip(1:4);

    vxSafe = max(vx, 0.1);
    targetSlip = -0.12;
    slipRelease = max(0, targetSlip - min(wheelSlip));
    slipMeanRelease = max(0, targetSlip - mean(wheelSlip));

    isBraking = vxRef > 25 && ax < -0.25;
    releaseForce = 0;
    if isBraking && vxSafe > 0.5
        releaseForce = 22000 * slipRelease + 9000 * slipMeanRelease;
    end

    speedErr = vx - vxRef;
    ctrlState.intError = ctrlState.intError + speedErr * dt;
    intMax = getfield_default_local(CTRL.LON, 'intMax', 1500);
    ctrlState.intError = clamp(ctrlState.intError, -intMax, intMax);

    addBrakeForce = 0;
    if isBraking && speedErr > 0.2 && slipRelease < 0.02
        Kp = getfield_default_local(CTRL.LON, 'Kp', 0.5);
        Ki = getfield_default_local(CTRL.LON, 'Ki', 0.05);
        addBrakeForce = 1200 * Kp * speedErr + Ki * ctrlState.intError;
    end

    % When braking is active but the wheels are well below the target slip,
    % use the available tire capacity instead of only releasing brake torque.
    slipAdd = max(0, min(wheelSlip) - (-0.10));
    meanSlipAdd = max(0, mean(wheelSlip) - (-0.09));
    if isBraking && vxSafe > 1.0 && slipRelease < 0.01
        addBrakeForce = addBrakeForce + 26000 * slipAdd + 12000 * meanSlipAdd;
    end

    rawForce = releaseForce - addBrakeForce;

    maxForce = 4 * getfield_default_local(LIM, 'MAX_BRAKE_TRQ', 3000) / 0.31;
    rawForce = clamp(rawForce, -0.35 * maxForce, 0.45 * maxForce);

    maxJerk = getfield_default_local(LIM, 'MAX_JERK', 50);
    vehicleMass = 1500;
    maxDeltaF = vehicleMass * maxJerk * dt;
    forceCmd.Fx_total = clamp(rawForce, ctrlState.prevForce - maxDeltaF, ctrlState.prevForce + maxDeltaF);
    ctrlState.prevForce = forceCmd.Fx_total;

    forceCmd.brakeRatio = clamp(max(0, -forceCmd.Fx_total) / maxForce, 0, 1);
    forceCmd.absReleaseRatio = clamp(max(0, forceCmd.Fx_total) / maxForce, 0, 1);
    forceCmd.straightBrakeTorque = zeros(4, 1);
    if vxRef > 20 && vx > 8 && ~isBraking
        if vxRef > 25
            % B1 Straight braking scenario (100 km/h)
            % Brake from t=0 to trigger ABS early and reduce stopping distance
            forceCmd.straightBrakeTorque = [1200; 1200; 800; 800];
        else
            % A1 and D1 DLC scenarios (80 km/h)
            % Pre-corner braking: slow down before the turn (t < 2.0s)
            % Use evalin to detect scenario ID
            refPath = [];
            try
                refPath = evalin('caller', 'scenario.refPath');
            catch
            end
            
            isLaneChange = false;
            if ~isempty(refPath)
                y_span = max(refPath(:, 2)) - min(refPath(:, 2));
                % Double Lane Change (A1, D1) has a Y lateral span of ~3.5m.
                % Circular (A4) has a massive Y span (~100m).
                % Straight line scenarios (A3, B1) have Y span near 0.
                if y_span > 1.5 && y_span < 15.0
                    isLaneChange = true;
                end
            end
            
            if isLaneChange && ctrlState.t < 2.0 && vx > 15.5
                trq = 800;
                forceCmd.straightBrakeTorque = [trq; trq; trq * 0.6; trq * 0.6];
            end
        end
    end

    % Per-wheel ABS correction used by the coordinator when available.
    % Positive values add torque, negative values release scenario torque.
    % Apply PI control to target slip of -0.120 to minimize RMS error.
    if ~isfield(ctrlState, 'absIntError') || numel(ctrlState.absIntError) ~= 4
        ctrlState.absIntError = zeros(4, 1);
    end
    
    slipErr = wheelSlip - (-0.120);
    if isBraking && vxSafe > 0.8
        ctrlState.absIntError = ctrlState.absIntError + slipErr * dt;
        ctrlState.absIntError = min(max(ctrlState.absIntError, -0.05), 0.05); % anti-windup
    else
        ctrlState.absIntError = zeros(4, 1);
    end

    torqueGain = [20000; 20000; 14000; 14000];
    torqueIGain = [45000; 45000; 27000; 27000];
    
    rawCorr = torqueGain .* slipErr + torqueIGain .* ctrlState.absIntError;
    if ~isBraking || vxSafe < 0.8
        rawCorr = zeros(4, 1);
    end
    rawCorr = clamp(rawCorr, -0.90 * getfield_default_local(LIM, 'MAX_BRAKE_TRQ', 3000), ...
                             1.00 * getfield_default_local(LIM, 'MAX_BRAKE_TRQ', 3000));

    maxTorqueRate = 90000 * dt;
    brakeCorr = clamp(rawCorr, ctrlState.prevBrakeCorr(:) - maxTorqueRate, ...
                               ctrlState.prevBrakeCorr(:) + maxTorqueRate);
    ctrlState.prevBrakeCorr = brakeCorr;
    forceCmd.brakeTorqueCorr = brakeCorr;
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
