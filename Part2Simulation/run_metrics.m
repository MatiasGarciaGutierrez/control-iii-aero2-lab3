function R = run_metrics(id, ref, hw, S, DISTURB)
%RUN_METRICS  Tracking-error metrics of one run, hardware and simulation on the SAME window
%   [0, end of the hardware record].  Error = reference - angle, per axis [yaw pitch].
%
%   R = run_metrics('2.1', ref, hw, S, DISTURB)
%   ref, hw   from read_hw_fig;  S from sim_run;  DISTURB  K x 2 [t0 t1] hand disturbances
%   R.hw_rms, R.hw_peak, R.sim_rms, R.sim_peak            (1 x 2, rad)
%   R.hw_rms_ex, ... the same with the DISTURB intervals left out
%   (runs 1.0/1.1: the simulation is NaN inside the bands, so sim_rms/sim_peak are NaN and only
%   the *_ex values compare hardware and simulation on the same samples)
%   R.sim_maxV  max |V| of both motors [V];  R.sim_pct_sat  % samples with a motor at +-24 V
%   R.ref_diff  max |recorded reference - simulated reference| (check that both use the same one)

T  = hw.t(end);
th = hw.t;
ts = S.t(S.t <= T + 1e-9);
ks = S.t <= T + 1e-9;

eh = ref.q - hw.q;                                   % hardware: recorded reference - measured
es = S.ref.q(ks, :) - S.sim.q(ks, :);                % simulation: own reference - simulated

outH = inAny(th, DISTURB);
outS = inAny(ts, DISTURB);

R = struct();
R.id = id;
R.T = T;
R.n_disturb = size(DISTURB, 1);
R.hw_rms   = rms(eh, 1);          R.hw_peak   = max(abs(eh), [], 1);
R.sim_rms  = rms(es, 1);          R.sim_peak  = max(abs(es), [], 1, 'includenan');
R.hw_rms_ex  = rms(eh(~outH, :), 1);   R.hw_peak_ex  = max(abs(eh(~outH, :)), [], 1);
R.sim_rms_ex = rms(es(~outS, :), 1);   R.sim_peak_ex = max(abs(es(~outS, :)), [], 1);
V = S.V(ks, :);
V = V(all(isfinite(V), 2), :);                       % piecewise runs: no simulation inside the bands
R.sim_maxV = max(abs(V(:)));
R.sim_pct_sat = 100 * mean(any(abs(V) >= 24 - 1e-6, 2));
rs = interp1(S.ref.t, S.ref.q, th, 'previous', 'extrap');
R.ref_diff = max(abs(rs(:) - ref.q(:)));
R.gains = S.gains;

fprintf(['run %s (0-%.1f s): RMS yaw/pitch  hw %.4f / %.4f   sim %.4f / %.4f rad;  ' ...
         'peak hw %.3f / %.3f  sim %.3f / %.3f rad;  sim max|V| %.1f V, %.2f %% at limit;  ' ...
         'ref diff %.2g rad\n'], id, T, R.hw_rms, R.sim_rms, R.hw_peak, R.sim_peak, ...
         R.sim_maxV, R.sim_pct_sat, R.ref_diff);
end

function m = inAny(t, D)
m = false(size(t));
for k = 1:size(D, 1), m = m | (t >= D(k, 1) & t <= D(k, 2)); end
end
