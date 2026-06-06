function actuatorCmd = ctrl_coordinator(latCmd, lonCmd, verCmd, vx, VEH, CTRL, LIM)
%CTRL_COORDINATOR Actuator Allocation
%   AFS + 종방향 F/R 제동 + per-wheel ABS 보정(brakeTorqueCorr) + ESC 차동 제동 + CDC

    maxSteer = LIM.MAX_STEER_ANGLE;
    maxBrake = LIM.MAX_BRAKE_TRQ;
    rw       = VEH.rw;
    trackF   = max(VEH.track_f, 0.5);
    trackR   = max(VEH.track_r, 0.5);

    %% AFS 조향각
    steer = latCmd.steerAngle;
    actuatorCmd.steerAngle = max(-maxSteer, min(maxSteer, steer));

    brakeTorque = zeros(4,1);

    %% 종방향 F/R 제동 (FxTotal 부호 반전 → 실제 brake torque)
    FxTotal = lonCmd.Fx_total;
    if abs(FxTotal) > 0
        totalTorque = abs(FxTotal) * rw;
        frontTorque = 0.60 * totalTorque / 2;
        rearTorque  = 0.40 * totalTorque / 2;
        % FxTotal > 0 → 해제(signBrake=-1), FxTotal < 0 → 추가(signBrake=+1)
        signBrake = -sign(FxTotal);
        brakeTorque = brakeTorque + signBrake * [frontTorque; frontTorque; rearTorque; rearTorque];
    end

    %% Per-wheel ABS 보정 (brakeTorqueCorr 또는 absTorque)
    if isfield(lonCmd, 'brakeTorqueCorr') && ~isempty(lonCmd.brakeTorqueCorr)
        corr = lonCmd.brakeTorqueCorr(:);
        if numel(corr) < 4; corr = [corr; zeros(4-numel(corr),1)]; end
        brakeTorque = brakeTorque + corr(1:4);
    elseif isfield(lonCmd, 'absTorque') && ~isempty(lonCmd.absTorque)
        brakeTorque = brakeTorque + lonCmd.absTorque(:);
    end

    %% ESC 차동 제동 (yaw moment → left/right 차이)
    Mz = latCmd.yawMoment;
    if abs(Mz) > 0
        frontShare = 0.60;
        rearShare  = 0.40;
        dTf = abs(Mz) * frontShare * rw / trackF;
        dTr = abs(Mz) * rearShare  * rw / trackR;
        if Mz > 0
            % 양의 Mz (좌회전 보조) → 우측 제동
            brakeTorque = brakeTorque + [0; dTf; 0; dTr];
        else
            % 음의 Mz (우회전 보조) → 좌측 제동
            brakeTorque = brakeTorque + [dTf; 0; dTr; 0];
        end
    end

    %% 최종 클리핑 (ABS 해제는 음수 허용)
    brakeTorque = max(-0.75*maxBrake, min(maxBrake, brakeTorque));
    actuatorCmd.brakeTorque = brakeTorque(:);

    %% CDC
    if isempty(verCmd)
        actuatorCmd.dampingCoeff = 1500 * ones(4,1);
    else
        damping = verCmd(:);
        if numel(damping) == 1; damping = damping * ones(4,1); end
        cMin = CTRL.VER.cMin;
        cMax = CTRL.VER.cMax;
        actuatorCmd.dampingCoeff = max(cMin, min(cMax, damping(1:4)));
    end
end
