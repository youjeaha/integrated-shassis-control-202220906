function [dampingCmd, ctrlState] = ctrl_vertical(suspState, ctrlState, CTRL, dt)
%CTRL_VERTICAL CDC 제어기 — passive 기본값 (수직 방향 미구현)
%   C1/C2 보너스 시나리오 전용, 채점 KPI 없음.

    dampingCmd = 1500 * ones(4, 1);
end
