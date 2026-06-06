function [deltaAdd, ctrlState] = ctrl_lateral(yawRateRef, yawRate, slipAngle, vx, ctrlState, CTRL, LIM, dt)
%CTRL_LATERAL 횡방향 제어기 (AFS + ESC)
%   AFS steer 최대 5° 제한 → step spike 억제, overshoot 개선
%   저속 gain 감쇠(speedScale) + 고속 감쇠(highSpeedDamp)
%   ESC: β-limiter via yaw moment

    if nargin < 8 || isempty(dt) || dt <= 0; dt = 1e-3; end
    if ~isfield(ctrlState, 'intError');  ctrlState.intError  = 0; end
    if ~isfield(ctrlState, 'prevError'); ctrlState.prevError = 0; end

    vxSafe = max(abs(vx), 0.1);

    % 속도 스케일링: cap 0.9 → 고속에서 과도한 AFS 억제 (LTR 개선)
    speedScale    = min(max(vxSafe / 20.0, 0.25), 0.9);
    highSpeedDamp = 1.0 / (1.0 + max(vxSafe - 22.0, 0.0) / 18.0);

    err = yawRateRef - yawRate;

    ctrlState.intError = ctrlState.intError + err * dt;
    intMax = 0.20;   % 타이트한 적분 한계 → SS windup 방지
    ctrlState.intError = max(-intMax, min(intMax, ctrlState.intError));

    derr = (err - ctrlState.prevError) / dt;
    ctrlState.prevError = err;

    Kp = CTRL.LAT.Kp;
    Ki = CTRL.LAT.Ki;
    Kd = CTRL.LAT.Kd;

    steerCmd = (Kp * err + Ki * ctrlState.intError + Kd * derr) ...
             * speedScale * highSpeedDamp;

    % AFS 5° 상한 — spike 크기 제어, overshoot 억제
    steerLimit = min(LIM.MAX_STEER_ANGLE, deg2rad(5.0));
    deltaAdd.steerAngle = max(-steerLimit, min(steerLimit, steerCmd));

    %% ESC: β-limiter (soft/hard threshold, 이중 구간)
    betaSoft = deg2rad(2.0);
    betaHard = deg2rad(5.0);
    betaAbs  = abs(slipAngle);
    yawMoment = 0;
    if betaAbs > betaSoft
        betaExcess = min(betaAbs - betaSoft, betaHard - betaSoft);
        betaGain   = 8500;
        yawMoment  = -sign(slipAngle) * betaGain * betaExcess * min(vxSafe / 20.0, 1.6);
    end
    yawLimit = 2800;
    deltaAdd.yawMoment = max(-yawLimit, min(yawLimit, yawMoment));
end
