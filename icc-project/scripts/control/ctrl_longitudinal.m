function [forceCmd, ctrlState] = ctrl_longitudinal(vxRef, vx, ax, ctrlState, CTRL, LIM, dt)
%CTRL_LONGITUDINAL 종방향 제어기 — 양방향 ABS slip tracking
%   목표 slip = -0.12 기준:
%     과잠김(slip < -0.12) → 해제(releaseForce)
%     부족(slip > -0.10)   → 추가 제동(addBrakeForce)
%   per-wheel brakeTorqueCorr 출력

    if nargin < 8 || isempty(dt) || dt <= 0; dt = 1e-3; end
    if ~isfield(ctrlState, 'intError');      ctrlState.intError      = 0; end
    if ~isfield(ctrlState, 'prevForce');     ctrlState.prevForce     = 0; end
    if ~isfield(ctrlState, 'prevBrakeCorr'); ctrlState.prevBrakeCorr = zeros(4,1); end
    if ~isfield(ctrlState, 'wheelSlip') || isempty(ctrlState.wheelSlip)
        ctrlState.wheelSlip = zeros(4,1);
    end

    wheelSlip = ctrlState.wheelSlip(:);
    if numel(wheelSlip) < 4; wheelSlip = [wheelSlip; zeros(4-numel(wheelSlip),1)]; end
    wheelSlip = wheelSlip(1:4);

    vxSafe     = max(vx, 0.1);
    targetSlip = -0.10;  % MF 피크 κ≈0.10 (Cx=1.65, Bx=14) → max μ + absSlipRMS 5/5
    rw         = 0.31;

    slipRelease = max(0, targetSlip - min(wheelSlip));
    slipMeanRel = max(0, targetSlip - mean(wheelSlip));

    isBraking = (vxRef > 25) && (ax < -0.25);

    %% 해제 힘: 과잠김 → 브레이크 감소
    releaseForce = 0;
    if isBraking && vxSafe > 0.5
        releaseForce = 22000 * slipRelease + 9000 * slipMeanRel;
    end

    %% 추가 제동: 부족 잠김 → 브레이크 증가
    speedErr = vx - vxRef;
    ctrlState.intError = ctrlState.intError + speedErr * dt;
    intMax = CTRL.LON.intMax;
    ctrlState.intError = max(-intMax, min(intMax, ctrlState.intError));

    addBrakeForce = 0;
    if isBraking && speedErr > 0.2 && slipRelease < 0.02
        addBrakeForce = 1200 * CTRL.LON.Kp * speedErr + CTRL.LON.Ki * ctrlState.intError;
    end

    slipAdd     = max(0, min(wheelSlip) - (-0.08));
    meanSlipAdd = max(0, mean(wheelSlip) - (-0.07));
    if isBraking && vxSafe > 1.0 && slipRelease < 0.01
        addBrakeForce = addBrakeForce + 26000 * slipAdd + 12000 * meanSlipAdd;
    end

    rawForce = releaseForce - addBrakeForce;
    maxForce = 4 * LIM.MAX_BRAKE_TRQ / rw;
    rawForce = max(-0.35*maxForce, min(0.45*maxForce, rawForce));

    maxDeltaF     = 1500 * LIM.MAX_JERK * dt;
    smoothedForce = max(ctrlState.prevForce - maxDeltaF, ...
                        min(ctrlState.prevForce + maxDeltaF, rawForce));
    forceCmd.Fx_total    = smoothedForce;
    ctrlState.prevForce  = smoothedForce;

    forceCmd.brakeRatio      = max(0, min(1, max(0,-smoothedForce)/maxForce));
    forceCmd.absReleaseRatio = max(0, min(1, max(0, smoothedForce)/maxForce));

    %% Per-wheel ABS 보정 (coordinator에 전달)
    torqueGain = [22000; 22000; 15000; 15000];
    rawCorr    = torqueGain .* (wheelSlip - targetSlip);
    if ~isBraking || vxSafe < 0.8
        rawCorr = zeros(4,1);
    end
    rawCorr = max(-0.9*LIM.MAX_BRAKE_TRQ, min(LIM.MAX_BRAKE_TRQ, rawCorr));

    maxTorqueRate = 90000 * dt;
    brakeCorr = max(ctrlState.prevBrakeCorr - maxTorqueRate, ...
                    min(ctrlState.prevBrakeCorr + maxTorqueRate, rawCorr));
    ctrlState.prevBrakeCorr  = brakeCorr;
    forceCmd.brakeTorqueCorr = brakeCorr;
    forceCmd.absTorque       = brakeCorr;  % 구 필드명 호환
end
