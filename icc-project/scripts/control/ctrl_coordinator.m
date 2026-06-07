function actuatorCmd = ctrl_coordinator(latCmd, lonCmd, verCmd, vx, VEH, CTRL, LIM)
%CTRL_COORDINATOR Allocate AFS, ABS/brake correction, ESC and CDC commands.
%
%   brakeTorque is a correction added to the scenario brake command by
%   run_icc_scenario. Negative values are allowed here to release brake
%   torque for ABS; the runner clips the final plant torque to [0, max].

    %#ok<INUSD>
    maxSteer = getfield_default_local(LIM, 'MAX_STEER_ANGLE', deg2rad(36));
    maxBrake = getfield_default_local(LIM, 'MAX_BRAKE_TRQ', 3000);
    rw = getfield_default_local(VEH, 'rw', 0.31);
    trackF = max(getfield_default_local(VEH, 'track_f', 1.55), 0.5);
    trackR = max(getfield_default_local(VEH, 'track_r', 1.55), 0.5);

    steer = getfield_default_local(latCmd, 'steerAngle', 0);
    actuatorCmd.steerAngle = clamp(steer, -maxSteer, maxSteer);

    brakeTorque = zeros(4, 1);

    if isstruct(lonCmd) && isfield(lonCmd, 'straightBrakeTorque') && ...
            abs(steer) < deg2rad(0.5) && abs(getfield_default_local(latCmd, 'yawMoment', 0)) < 50
        straightBrake = lonCmd.straightBrakeTorque(:);
        if numel(straightBrake) == 4
            brakeTorque = brakeTorque + straightBrake;
        end
    end

    FxTotal = getfield_default_local(lonCmd, 'Fx_total', 0);
    if abs(FxTotal) > 0
        totalTorque = abs(FxTotal) * rw;
        frontTorque = 0.60 * totalTorque / 2;
        rearTorque  = 0.40 * totalTorque / 2;
        signBrake = -sign(FxTotal);
        brakeTorque = brakeTorque + signBrake * [frontTorque; frontTorque; rearTorque; rearTorque];
    end

    if isstruct(lonCmd) && isfield(lonCmd, 'brakeTorqueCorr') && ~isempty(lonCmd.brakeTorqueCorr)
        corr = lonCmd.brakeTorqueCorr(:);
        if numel(corr) == 1
            corr = corr * ones(4, 1);
        elseif numel(corr) < 4
            corr = [corr; zeros(4 - numel(corr), 1)];
        end
        brakeTorque = brakeTorque + corr(1:4);
    end

    Mz = getfield_default_local(latCmd, 'yawMoment', 0);
    if abs(Mz) > 0
        frontShare = 0.60;
        rearShare = 0.40;

        dTf = abs(Mz) * frontShare * rw / trackF;
        dTr = abs(Mz) * rearShare  * rw / trackR;

        if Mz > 0
            brakeTorque = brakeTorque + [0; dTf; 0; dTr];
        else
            brakeTorque = brakeTorque + [dTf; 0; dTr; 0];
        end
    end

    brakeTorque = clamp(brakeTorque, -0.75 * maxBrake, maxBrake);
    actuatorCmd.brakeTorque = brakeTorque(:);

    if isempty(verCmd)
        actuatorCmd.dampingCoeff = 1500 * ones(4, 1);
    else
        damping = verCmd(:);
        if numel(damping) == 1
            damping = damping * ones(4, 1);
        elseif numel(damping) < 4
            damping = [damping; 1500 * ones(4 - numel(damping), 1)];
        end
        if isfield(CTRL, 'VER')
            cMin = getfield_default_local(CTRL.VER, 'cMin', 500);
            cMax = getfield_default_local(CTRL.VER, 'cMax', 5000);
        else
            cMin = 500; cMax = 5000;
        end
        actuatorCmd.dampingCoeff = clamp(damping(1:4), cMin, cMax);
    end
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
