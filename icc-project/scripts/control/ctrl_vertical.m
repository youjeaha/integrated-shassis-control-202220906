function [dampingCmd, ctrlState] = ctrl_vertical(suspState, ctrlState, CTRL, dt)
%CTRL_VERTICAL CDC — On-off Skyhook 감쇠 제어
%   Skyhook 원리: sprung mass가 절대 좌표에서 정지하도록 감쇠를 변조.
%   조건: zs_dot * (zs_dot - zu_dot) > 0 → cMax, 아니면 cMin

    if isfield(suspState, 'zs_dot') && isfield(suspState, 'zu_dot') && ...
       ~isempty(suspState.zs_dot) && numel(suspState.zs_dot) == 4

        dampingCmd = zeros(4, 1);
        for i = 1:4
            rel_vel = suspState.zs_dot(i) - suspState.zu_dot(i);
            if suspState.zs_dot(i) * rel_vel > 0
                dampingCmd(i) = CTRL.VER.cMax;    % 5000 Ns/m
            else
                dampingCmd(i) = CTRL.VER.cMin;    % 500 Ns/m
            end
        end
    else
        % 상태 없음 (bicycle/3dof plant): 기본값
        dampingCmd = 1500 * ones(4, 1);
    end
end
