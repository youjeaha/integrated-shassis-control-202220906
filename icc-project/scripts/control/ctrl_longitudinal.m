function [forceCmd, ctrlState] = ctrl_longitudinal(vxRef, vx, ax, ctrlState, CTRL, LIM, dt)
%CTRL_LONGITUDINAL 종방향 제어기 (속도 추종 PI + ABS)
%   ABS는 ctrlState.wheelSlip (4×1 slip ratio, runner 주입) 으로 동작.

    %% 속도 추종 PI
    error_v = vxRef - vx;

    ctrlState.intError = ctrlState.intError + error_v * dt;
    int_limit = CTRL.LON.intMax / max(CTRL.LON.Kp, 1e-6);
    ctrlState.intError = max(-int_limit, min(int_limit, ctrlState.intError));

    Fx = CTRL.LON.Kp * error_v + CTRL.LON.Ki * ctrlState.intError;

    % 저크 제한
    max_dF   = LIM.MAX_JERK * 1500 * dt;
    dF       = Fx - ctrlState.prevForce;
    dF       = max(-max_dF, min(max_dF, dF));
    Fx       = ctrlState.prevForce + dF;
    ctrlState.prevForce = Fx;

    %% ABS: 과다 슬립 감지 → per-wheel 제동 감소 요청
    kappa_threshold = 0.12;
    abs_gain        = 2500;   % [Nm / unit_slip_excess]

    absTorque = zeros(4, 1);
    if ax < 0 && isfield(ctrlState, 'wheelSlip') && ~isempty(ctrlState.wheelSlip)
        for i = 1:4
            excess = abs(ctrlState.wheelSlip(i)) - kappa_threshold;
            if excess > 0
                absTorque(i) = -abs_gain * excess;   % 음수: 제동 감소 요청
            end
        end
    end

    forceCmd.Fx_total   = Fx;
    forceCmd.brakeRatio = 0;
    forceCmd.absTorque  = absTorque;
end
