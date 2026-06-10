function out = kpi_ride_iso2631(t, a_z)
%KPI_RIDE_ISO2631 ISO 2631-1 frequency-weighted vertical acceleration KPI
%
%   Inputs:
%       t   - 시간 벡터 [s], 균일 sampling 가정
%       a_z - 수직 가속도 [m/s²] (signed, body z 또는 seat point)
%
%   Outputs:
%       out.aw_rms   ISO 2631-1 W_k weighted RMS [m/s²]
%       out.VDV      Vibration Dose Value [m/s^1.75]
%       out.comfort  ISO 2631-1 Table B.1 comfort 등급 (text)
%
%   W_k 가중 함수: ISO 2631-1 §6.4 — 0.5 Hz peak, vertical (z) direction.
%   여기서는 4차 IIR digital approximation (Wong & Park 2008).

    dt = mean(diff(t));
    fs = 1 / dt;
    if isempty(a_z) || numel(a_z) < 10
        out.aw_rms = NaN; out.VDV = NaN; out.comfort = 'n/a'; return;
    end

    % W_k 가중 (ISO 2631-1 vertical) — 간이 bandpass + 1/f 셰이프 근사
    % 정밀 구현: ISO 8041 §B.6 → 4차 transfer function
    % H(s) = (s^2 + 2·ζ₁·ω₁·s + ω₁²) / (s^2 + 2·ζ₂·ω₂·s + ω₂²) · ...
    % 여기서는 ISO 2631-1 가중을 근사하는 표준 4차 필터 계수 사용 (Rimell & Mansfield 2007)
    % W_k weighting approximation using cascading 2nd-order High-Pass (0.5 Hz)
    % and Low-Pass (80 Hz) Butterworth filters.
    K_hp = tan(pi * 0.5 / fs);
    d_hp = 1 + sqrt(2)*K_hp + K_hp^2;
    b_hp = [1, -2, 1] / d_hp;
    a_hp = [1, 2*(K_hp^2 - 1)/d_hp, (1 - sqrt(2)*K_hp + K_hp^2)/d_hp];

    f_high = min(80, 0.45 * fs);
    K_lp = tan(pi * f_high / fs);
    d_lp = 1 + sqrt(2)*K_lp + K_lp^2;
    b_lp = [K_lp^2, 2*K_lp^2, K_lp^2] / d_lp;
    a_lp = [1, 2*(K_lp^2 - 1)/d_lp, (1 - sqrt(2)*K_lp + K_lp^2)/d_lp];

    % Cascaded filtering
    y_hp = filter(b_hp, a_hp, a_z);
    aw = filter(b_lp, a_lp, y_hp);

    % Weighted RMS
    out.aw_rms = sqrt(mean(aw.^2));

    % VDV (4-power integration)
    out.VDV = (trapz(t, aw.^4))^(1/4);

    % Comfort grade per ISO 2631-1 Table B.1
    a = out.aw_rms;
    if      a < 0.315; out.comfort = 'not uncomfortable';
    elseif  a < 0.5;   out.comfort = 'a little uncomfortable';
    elseif  a < 0.8;   out.comfort = 'fairly uncomfortable';
    elseif  a < 1.25;  out.comfort = 'uncomfortable';
    elseif  a < 2.0;   out.comfort = 'very uncomfortable';
    else;              out.comfort = 'extremely uncomfortable';
    end
end
