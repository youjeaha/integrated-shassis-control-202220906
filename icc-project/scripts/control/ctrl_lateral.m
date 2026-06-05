function [deltaAdd, ctrlState] = ctrl_lateral(yawRateRef, yawRate, slipAngle, vx, ctrlState, CTRL, LIM, dt)
%CTRL_LATERAL 횡방향 통합 제어기 (AFS + ESC)
%   PID yaw rate 추종 + slip angle β-limiter (ESC yaw moment)

    % 속도 스케일 팩터: 저속에서 강하게, 고속에서 약하게
    v_ref    = 20.0;
    f_vx     = min(max(vx / v_ref, 0.5), 2.0);

    %% AFS: PID yaw rate 추종 → 보조 조향각
    error = yawRateRef - yawRate;

    % 적분 (anti-windup)
    ctrlState.intError = ctrlState.intError + error * dt;
    ctrlState.intError = max(-CTRL.LAT.intMax, min(CTRL.LAT.intMax, ctrlState.intError));

    % 미분
    dError = (error - ctrlState.prevError) / dt;
    ctrlState.prevError = error;

    % PID 출력 (고속 → 게인 감소)
    steer = (CTRL.LAT.Kp / f_vx) * error ...
          + (CTRL.LAT.Ki / f_vx) * ctrlState.intError ...
          + (CTRL.LAT.Kd / f_vx) * dError;

    steer = max(-LIM.MAX_STEER_ANGLE, min(LIM.MAX_STEER_ANGLE, steer));

    %% ESC: slip angle β-limiter → yaw moment
    beta_threshold = deg2rad(3.0);   % ESC 개입 기준 3°
    K_beta = 5000 * f_vx;            % 고속일수록 강한 ESC

    Mz = 0;
    if abs(slipAngle) > beta_threshold
        Mz = -K_beta * sign(slipAngle) * (abs(slipAngle) - beta_threshold);
    end

    deltaAdd.steerAngle = steer;
    deltaAdd.yawMoment  = Mz;
end
