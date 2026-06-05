function actuatorCmd = ctrl_coordinator(latCmd, lonCmd, verCmd, vx, VEH, CTRL, LIM)
%CTRL_COORDINATOR Actuator Allocation — 횡/종/수직 명령 → actuator 변환
%   (1) ABS 음수 토크 보정  (2) 종방향 60:40 제동  (3) ESC 차동 제동  (4) AFS 통과

    brakeTorque = zeros(4, 1);

    %% (1) ABS 보정: 음수 토크로 시나리오 제동 감소
    if isfield(lonCmd, 'absTorque') && ~isempty(lonCmd.absTorque)
        brakeTorque = brakeTorque + lonCmd.absTorque;
    end

    %% (2) 추가 종방향 제동 (Fx < 0)
    if lonCmd.Fx_total < 0
        T = abs(lonCmd.Fx_total) * VEH.rw;   % 전체 제동력 → 총 토크
        brakeTorque(1) = brakeTorque(1) + T * 0.30;   % FL (전륜 60% → 각 30%)
        brakeTorque(2) = brakeTorque(2) + T * 0.30;   % FR
        brakeTorque(3) = brakeTorque(3) + T * 0.20;   % RL (후륜 40% → 각 20%)
        brakeTorque(4) = brakeTorque(4) + T * 0.20;   % RR
    end

    %% (3) ESC yaw moment → 차동 브레이크
    %   Mz > 0 (CCW) → 좌측(FL,RL) 제동 증가 → 차량 좌회전 보조
    %   Mz < 0 (CW)  → 우측(FR,RR) 제동 증가
    Mz = latCmd.yawMoment;
    if abs(Mz) > 1.0
        tf       = VEH.track_f / 2;   % 전륜 half-track [m]
        tr       = VEH.track_r / 2;   % 후륜 half-track [m]
        ratio_f  = 0.5;               % 전/후 분배 50:50

        % 한 쪽 wheel 에 추가되는 brake torque [Nm]
        dT_f = abs(Mz) * ratio_f * VEH.rw / tf;
        dT_r = abs(Mz) * (1 - ratio_f) * VEH.rw / tr;

        if Mz > 0
            brakeTorque(1) = brakeTorque(1) + dT_f;   % FL
            brakeTorque(3) = brakeTorque(3) + dT_r;   % RL
        else
            brakeTorque(2) = brakeTorque(2) + dT_f;   % FR
            brakeTorque(4) = brakeTorque(4) + dT_r;   % RR
        end
    end

    %% (4) AFS 조향각 통과 + saturation
    steer = max(-LIM.MAX_STEER_ANGLE, min(LIM.MAX_STEER_ANGLE, latCmd.steerAngle));

    %% (5) 최종 클리핑 (ABS는 음수 허용하여 시나리오 제동 감소 가능)
    brakeTorque = max(-LIM.MAX_BRAKE_TRQ, min(LIM.MAX_BRAKE_TRQ, brakeTorque));

    actuatorCmd.steerAngle   = steer;
    actuatorCmd.brakeTorque  = brakeTorque;
    actuatorCmd.dampingCoeff = verCmd;
end
