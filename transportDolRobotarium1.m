%% RELAY_DOL_ROBOTARIUM
% Division of labor in a two-stage relay (bucket brigade) transport swarm,
% for the Robotarium (Georgia Tech) MATLAB simulator.
%
%   Multi-robot behavior : Division of labor (specialization into roles,
%                          reallocation, and group size regulation)
%   Application area     : Transportation and logistics (warehouse relay)
%
% Packages arrive at a PICKUP zone and must reach a DEPOT. The route is split
% in two stages with a RELAY hub in the middle:
%     stage A robots :  pickup  -> relay   (short leg)
%     stage B robots :  relay   -> depot   (long leg)
% Every robot can work either stage. Each time a robot finishes a delivery it
% decides, using only local information, which stage to serve next, or to
% rest at a staging area. The decision is a response threshold rule where the
% stimulus is the queue of a stage divided by the number of robots already
% serving it (group size feedback). The relay queue links the two stages, so a
% slow stage makes its input queue grow and pulls robots toward it.
%
% Disturbances: demand surge (phase 2), depot unloading slows down which makes
% stage B the bottleneck (phase 3), two robots fail (phase 4).
%
% MODES
%   'threshold' proposed controller
%   'static'    fixed split, half the robots on each stage (baseline)
%   'greedy'    every free robot serves the stage with the longest queue
%
% SETUP (once)
%   1. Download robotarium-matlab-simulator from GitHub and open its folder.
%   2. In MATLAB run:  init
%   3. Copy this file into that folder.
%   4. Run:  relay_dol_robotarium
%   Needs the Optimization Toolbox (quadprog) like the official examples.
%
% OPTIONAL SETTINGS (define before running)
%   MODE, SHOW_FIG, MAKE_PLOTS, PHASE_LEN (default 100 s), SEED, SAVE_FIGS,
%   SKIP_INIT (debugging only; the real Robotarium always runs start-up)
%
% FOR HARDWARE SUBMISSION: set MAKE_PLOTS = false and make sure r.debug()
% reports no errors (no collisions, nothing outside the arena).

%% =========================================================
%  SETTINGS
%  =========================================================
if ~exist('MODE', 'var'),       MODE = 'threshold'; end
if ~exist('SHOW_FIG', 'var'),   SHOW_FIG = true;    end
if ~exist('MAKE_PLOTS', 'var'), MAKE_PLOTS = true;  end
if ~exist('PHASE_LEN', 'var'),  PHASE_LEN = 100;    end
if ~exist('SEED', 'var'),       SEED = 7;           end
if ~exist('SAVE_FIGS', 'var'),  SAVE_FIGS = false;  end
if ~exist('SKIP_INIT', 'var'),  SKIP_INIT = false;  end
assert(any(strcmp(MODE, {'threshold', 'static', 'greedy'})), ...
    'MODE must be threshold, static or greedy.');

if exist('OCTAVE_VERSION', 'builtin') ~= 0
    rand('twister', SEED); %#ok<RAND>
else
    rng(SEED, 'twister');
end

%% =========================================================
%  PARAMETERS
%  =========================================================
N = 12;                                   % robots

% Layout (arena x in [-1.6, 1.6], y in [-1, 1]). Every slot is at least 0.3 m from
% the walls (the boundary barrier pushes robots away from them) and at least
% 0.3 m from other slots (barrier effective spacing is safety_r + 2*proj_d).
Pslots = [-1.25 0.70; -0.95 0.70; -1.25 0.40; -0.95 0.40; -1.25 0.10; -0.95 0.10];   % wait at pickup
Rin    = [-0.50 0.70; -0.20 0.70; 0.10 0.70];                                         % stage A drops here
Rout   = [-0.50 0.40; -0.20 0.40; 0.10 0.40; 0.40 0.40; -0.35 0.10; -0.05 0.10; 0.25 0.10];  % stage B waits here
Dep    = [1.00 -0.10; 1.30 -0.10; 1.00 -0.40; 1.30 -0.40; 1.15 -0.70];               % stage B drops here
loadS = {Pslots, Rout};                   % where stage k robots wait and load
dropS = {Rin, Dep};                       % where stage k robots unload
NL = [size(Pslots, 1), size(Rout, 1)];
ND = [size(Rin, 1), size(Dep, 1)];
park_x = -1.0:0.3:0.5;                    % staging area for resting robots (2 rows of 6)
park = [repmat(park_x', 2, 1), [-0.40 * ones(6, 1); -0.70 * ones(6, 1)]];
maint = [-1.35 -0.70; -1.35 -0.40];       % maintenance corner for failed robots

% Motion (first order navigation, Lyapunov function V = f(q - g))
rho = 0.25;  vmax = 0.10;  kn = vmax * rho;  arr_r = 0.10;
proj_d = 0.04;                            % projection distance of the control point [m]
safety_r = 0.17;                          % barrier safety radius [m]

% Task timing [s]
t_load = 1.5;  t_unload_relay = 1.5;  t_unload_depot = [1.5 15];   % depot slows down in phases 3-4
t_wait = 15;  t_resample = 1;  t_stuck = 40;

% Response thresholds and learning
th0 = 1.5;  thmin = 0.5;  thmax = 3;  th_down = 0.15;  th_up = 0.05;
Qmax = 30;

% Demand [packages/s] per phase at the pickup zone
lam_tab = [0.06 0.10 0.11 0.07];
fail_t = 3 * PHASE_LEN;  fail_idx = [3 8];

%% =========================================================
%  ROBOTARIUM INITIALIZATION
%  =========================================================
r = Robotarium('NumberOfRobots', N, 'ShowFigure', SHOW_FIG, ...
               'SkipInitialization', SKIP_INIT);
dt = r.time_step;
n_iter = round(4 * PHASE_LEN / dt);

A = zeros(n_iter, 1);                     % identical demand for every MODE
for it = 1:n_iter
    ph = min(4, floor((it - 1) * dt / PHASE_LEN) + 1);
    A(it) = rand < lam_tab(ph) * dt;
end

[si_to_uni, uni_to_si] = create_si_to_uni_mapping('ProjectionDistance', proj_d);
uni_barrier = create_uni_barrier_certificate_with_boundary( ...
    'SafetyRadius', safety_r, 'ProjectionDistance', proj_d);

%% =========================================================
%  STATE
%  =========================================================
IDLE = 0; GOLOAD = 1; WAIT = 2; LOAD = 3; GODROP = 4; UNLOAD = 5; DEAD = 6;

state = zeros(N, 1);  role = zeros(N, 1);       % role 1 = stage A, 2 = stage B
sl = zeros(N, 1);  dsl = zeros(N, 1);           % load slot, drop slot
carry = zeros(N, 1);  timer = inf(N, 1);
wait_start = zeros(N, 1);  wait_acc = zeros(N, 1);
t_eng = zeros(N, 1);  t_move = zeros(N, 1);
next_dec = t_resample * rand(N, 1);
tgt = park;
th = th0 * ones(N, 2);                          % thresholds for stage A, stage B
q = [0 0];                                      % q(1) pickup queue, q(2) relay queue
n = [0 0];                                      % robots committed to stage A, stage B
load_used = {false(1, NL(1)), false(1, NL(2))};
drop_used = {false(1, ND(1)), false(1, ND(2))};
delivered = 0;  lost = 0;  failed = false;
cyc_t = [];  cyc_r = [];  cyc_v = [];

log_every = round(1 / dt);
nlog = floor(n_iter / log_every);
Lt = zeros(nlog, 1);  Lq = zeros(nlog, 2);  Ln = zeros(nlog, 2);
Ld = zeros(nlog, 1);  Lidle = zeros(nlog, 1);  Lwait = zeros(nlog, 1);
jlog = 0;

%% =========================================================
%  PLOT INITIALIZATION
%  =========================================================
x = r.get_poses();
cA = [0.85 0.33 0.10];  cB = [0.00 0.45 0.74];
if SHOW_FIG
    hold on;
    rectangle('Position', [-1.45 0.00 0.70 0.85], 'EdgeColor', cA, 'LineWidth', 1.2);
    rectangle('Position', [-0.65 0.00 1.30 0.85], 'EdgeColor', [0.4 0.4 0.4], 'LineWidth', 1.2);
    rectangle('Position', [0.85 -0.85 0.60 0.80], 'EdgeColor', cB, 'LineWidth', 1.2);
    rectangle('Position', [-1.20 -0.85 1.90 0.60], 'EdgeColor', [0.6 0.6 0.6], 'LineStyle', '--');
    htxt = zeros(1, 3);
    htxt(1) = text(-1.10, 0.92, '', 'HorizontalAlignment', 'center', 'FontSize', 9);
    htxt(2) = text(0.0, 0.92, '', 'HorizontalAlignment', 'center', 'FontSize', 9);
    htxt(3) = text(1.15, 0.05, '', 'HorizontalAlignment', 'center', 'FontSize', 9);
    text(-0.25, -0.93, 'staging', 'HorizontalAlignment', 'center', 'FontSize', 8, 'Color', [0.5 0.5 0.5]);
    hr = zeros(1, N);
    for i = 1:N
        hr(i) = plot(x(1, i), x(2, i), 'o', 'MarkerSize', 14, 'LineWidth', 2, 'Color', [0.6 0.6 0.6]);
    end
    htitle = title('');
end
r.step();

%% =========================================================
%  MAIN LOOP
%  =========================================================
for it = 1:n_iter
    x = r.get_poses();
    t = (it - 1) * dt;
    xi = uni_to_si(x);                       % 2 x N projected control points
    pos = xi';                               % N x 2

    phase = min(4, floor(t / PHASE_LEN) + 1);
    tu = [t_unload_relay, t_unload_depot(1 + (phase >= 3))];   % unloading time per stage

    % ---- package arrivals at the pickup zone ----
    q(1) = q(1) + A(it);
    if q(1) > Qmax, lost = lost + q(1) - Qmax;  q(1) = Qmax; end

    % ---- robot failures: leave service, drive to the maintenance corner ----
    if ~failed && t >= fail_t
        failed = true;
        for jf = 1:numel(fail_idx)
            i = fail_idx(jf);
            k = role(i);
            if k > 0
                n(k) = n(k) - 1;
                if sl(i) > 0, load_used{k}(sl(i)) = false; end
                if dsl(i) > 0, drop_used{k}(dsl(i)) = false; end
            end
            if carry(i) > 0, lost = lost + 1; end
            carry(i) = 0;  state(i) = DEAD;  role(i) = 0;  sl(i) = 0;  dsl(i) = 0;
            tgt(i, :) = maint(jf, :);
        end
    end

    % ---- arrivals at load slot / drop slot ----
    d = sqrt(sum((pos - tgt) .^ 2, 2));
    idx = find(state == GOLOAD & d < arr_r);
    state(idx) = WAIT;  wait_start(idx) = t;
    idx = find(state == GODROP & d < arr_r);
    state(idx) = UNLOAD;
    for i = idx', timer(i) = t + tu(role(i)); end

    % ---- serve waiting robots, first come first served ----
    for k = 1:2
        if q(k) >= 1
            w = find(state == WAIT & role == k);
            if ~isempty(w)
                [~, ord] = sort(wait_start(w));  w = w(ord);
                nload = min(floor(q(k)), numel(w));
                for j = 1:nload
                    i = w(j);
                    state(i) = LOAD;  timer(i) = t + t_load;
                    carry(i) = k;  q(k) = q(k) - 1;
                    wait_acc(i) = t - wait_start(i);
                end
            end
        end
    end

    % ---- loading finished: free the load slot, take a drop slot ----
    idx = find(state == LOAD & t >= timer);
    for i = idx'
        k = role(i);
        freeD = find(~drop_used{k});
        if ~isempty(freeD)                   % otherwise keep waiting and retry
            [~, o] = min(sum((dropS{k}(freeD, :) - pos(i, :)) .^ 2, 2));
            js = freeD(o);
            drop_used{k}(js) = true;  dsl(i) = js;
            load_used{k}(sl(i)) = false;  sl(i) = 0;
            state(i) = GODROP;  tgt(i, :) = dropS{k}(js, :);  t_move(i) = t;
        end
    end

    % ---- unloading finished ----
    dec = [];
    idx = find(state == UNLOAD & t >= timer);
    for i = idx'
        k = role(i);
        if k == 1
            q(2) = q(2) + 1;                 % package arrives at the relay
        else
            delivered = delivered + 1;       % package reaches the depot
        end
        cyc_t(end + 1) = t;  cyc_r(end + 1) = k;  cyc_v(end + 1) = t - t_eng(i) - wait_acc(i); %#ok<SAGROW>
        if strcmp(MODE, 'threshold')         % reinforce served stage, forget the other
            old = th(i, k);
            th(i, :) = min(thmax, th(i, :) + th_up);
            th(i, k) = max(thmin, old - th_down);
        end
        drop_used{k}(dsl(i)) = false;  dsl(i) = 0;
        n(k) = n(k) - 1;  role(i) = 0;  carry(i) = 0;  state(i) = IDLE;
        next_dec(i) = t + t_resample;
        dec(end + 1) = i; %#ok<SAGROW>
    end

    % ---- give up waiting for a package (not for static) ----
    if ~strcmp(MODE, 'static')
        idx = find(state == WAIT & (t - wait_start) > t_wait);
        for i = idx'
            k = role(i);
            n(k) = n(k) - 1;  load_used{k}(sl(i)) = false;
            role(i) = 0;  sl(i) = 0;  state(i) = IDLE;
            tgt(i, :) = park(i, :);  next_dec(i) = t + t_resample;
        end
    end

    % ---- stuck guard: pick another slot if a trip takes too long ----
    idx = find((state == GOLOAD | state == GODROP) & (t - t_move) > t_stuck);
    for i = idx'
        t_move(i) = t;  k = role(i);
        if state(i) == GOLOAD
            freeL = find(~load_used{k});
            if ~isempty(freeL)
                load_used{k}(sl(i)) = false;
                js = freeL(randi(numel(freeL)));
                load_used{k}(js) = true;  sl(i) = js;  tgt(i, :) = loadS{k}(js, :);
            end
        else
            freeD = find(~drop_used{k});
            if ~isempty(freeD)
                drop_used{k}(dsl(i)) = false;
                js = freeD(randi(numel(freeD)));
                drop_used{k}(js) = true;  dsl(i) = js;  tgt(i, :) = dropS{k}(js, :);
            end
        end
    end

    % ---- free robots re-evaluate at a fixed rate ----
    idx = find(state == IDLE & t >= next_dec);
    dec = [dec, idx'];

    % ---- role selection (finite state machine transition IDLE -> GOLOAD) ----
    for i = dec
        chosen = 0;
        switch MODE
            case 'static'
                chosen = 2 - mod(i, 2);                  % odd robots stage A, even robots stage B
            case 'greedy'
                [qm, km] = max(q);
                if qm >= 1, chosen = km; end
            case 'threshold'
                xs = q ./ (n + 1);                       % stimulus per prospective member
                Pk = xs .^ 2 ./ (xs .^ 2 + th(i, :) .^ 2);
                for k = randperm(2)
                    if rand < Pk(k), chosen = k; break; end
                end
        end
        js = 0;
        if chosen > 0
            js = find(~load_used{chosen}, 1, 'first');
            if isempty(js), chosen = 0; js = 0; end
        end
        if chosen > 0
            role(i) = chosen;  n(chosen) = n(chosen) + 1;  state(i) = GOLOAD;
            load_used{chosen}(js) = true;  sl(i) = js;
            tgt(i, :) = loadS{chosen}(js, :);
            t_eng(i) = t;  t_move(i) = t;  wait_acc(i) = 0;
        else
            state(i) = IDLE;  tgt(i, :) = park(i, :);  next_dec(i) = t + t_resample;
        end
    end

    % ---- navigation: dxi = -k grad f(e), f = sqrt(1 + (|e|/rho)^2) - 1 ----
    e = (pos - tgt)';
    dd = sqrt(sum(e .^ 2, 1));
    dxi = -kn * e ./ (rho ^ 2 * sqrt(1 + (dd / rho) .^ 2));

    % ---- unicycle mapping, safety layer, send to the Robotarium ----
    dxu = si_to_uni(dxi, x);
    dxu = uni_barrier(dxu, x);
    r.set_velocities(1:N, dxu);
    r.step();

    % ---- logging ----
    if mod(it, log_every) == 0 && jlog < nlog
        jlog = jlog + 1;
        Lt(jlog) = t;  Lq(jlog, :) = q;  Ln(jlog, :) = n;
        Ld(jlog) = delivered;  Lidle(jlog) = sum(state == IDLE);
        Lwait(jlog) = sum(state == WAIT);
    end

    % ---- live visualization ----
    if SHOW_FIG && mod(it, 3) == 0
        for i = 1:N
            if state(i) == DEAD
                c = [0 0 0];
            elseif role(i) == 1
                c = cA;
            elseif role(i) == 2
                c = cB;
            else
                c = [0.6 0.6 0.6];
            end
            set(hr(i), 'XData', x(1, i), 'YData', x(2, i), 'Color', c);
        end
        set(htxt(1), 'String', sprintf('PICKUP q1=%d  A=%d', q(1), n(1)));
        set(htxt(2), 'String', sprintf('RELAY q2=%d', q(2)));
        set(htxt(3), 'String', sprintf('DEPOT  B=%d', n(2)));
        set(htitle, 'String', sprintf('%s | t = %3.0f s | phase %d | delivered %d', ...
                                      MODE, t, phase, delivered));
    end
end

%% =========================================================
%  DEBUG REPORT (collisions, boundary, actuator limits)
%  =========================================================
r.debug();

%% =========================================================
%  RESULTS
%  =========================================================
Lt = Lt(1:jlog);  Lq = Lq(1:jlog, :);  Ln = Ln(1:jlog, :);  Ld = Ld(1:jlog);
Lidle = Lidle(1:jlog);  Lwait = Lwait(1:jlog);

% measured stage cycle times per phase (travel plus handling, no waiting)
Tk = nan(4, 2);
for ph = 1:4
    for k = 1:2
        sel = cyc_t >= (ph - 1) * PHASE_LEN & cyc_t < ph * PHASE_LEN & cyc_r == k;
        if any(sel), Tk(ph, k) = mean(cyc_v(sel)); end
    end
end
for k = 1:2                                           % fill phases without data
    Tk(isnan(Tk(:, k)), k) = mean(cyc_v(cyc_r == k));
end
nstar = zeros(jlog, 2);
for j = 1:jlog
    ph = min(4, floor(Lt(j) / PHASE_LEN) + 1);
    nstar(j, :) = lam_tab(ph) * Tk(ph, :);            % required group sizes lambda * T_stage
end
backlog = sum(Lq, 2);
lam_mean = mean(lam_tab);
fprintf('\nMODE = %s, seed = %d\n', MODE, SEED);
fprintf('Stage cycle times [s] per phase (A, B):\n');
for ph = 1:4, fprintf('  phase %d: T_A = %5.1f   T_B = %5.1f   max throughput with all robots = %.3f /s\n', ...
        ph, Tk(ph, 1), Tk(ph, 2), N / (Tk(ph, 1) + Tk(ph, 2))); end
fprintf('Delivered %d | lost %d | mean backlog %.2f | peak backlog %d | free robots %.1f | waiting robots %.1f\n', ...
        delivered, lost, mean(backlog), max(backlog), mean(Lidle), mean(Lwait));
fprintf('Mean backlog / mean arrival rate (queue delay estimate) = %.1f s\n', mean(backlog) / lam_mean);

fprintf('\nPhase averages over the last half of each phase (committed robots vs required):\n');
fprintf('%-8s %-18s %-18s\n', 'phase', 'mean n (A  B)', 'required n* (A  B)');
for a = 1:4
    w = Lt >= (a - 0.5) * PHASE_LEN & Lt < a * PHASE_LEN;
    if any(w)
        fprintf('%-8d %6.1f %6.1f      %6.1f %6.1f\n', a, mean(Ln(w, :), 1), mean(nstar(w, :), 1));
    end
end

%% =========================================================
%  ANALYSIS PLOTS
%  =========================================================
if MAKE_PLOTS
    f1 = figure('Name', 'Role allocation', 'Position', [100 100 800 650]);
    names = {'Stage A (pickup to relay)', 'Stage B (relay to depot)'};
    cc = [cA; cB];
    for k = 1:2
        subplot(2, 1, k);  hold on;
        plot(Lt, Ln(:, k), '-', 'Color', 0.5 * cc(k, :) + 0.5, 'LineWidth', 0.8);
        plot(Lt, filter(ones(10, 1) / 10, 1, Ln(:, k)), '-', 'Color', cc(k, :), 'LineWidth', 2);
        plot(Lt, nstar(:, k), 'k--', 'LineWidth', 1.2);
        for a = 1:3, plot(a * PHASE_LEN * [1 1], [0 12], ':', 'Color', [.5 .5 .5]); end
        ylabel('Robots');  grid on;  axis([0 4 * PHASE_LEN 0 12]);
        title(sprintf('%s: group size and required size (%s)', names{k}, MODE));
        if k == 1, legend('n', 'n (10 s mean)', 'n^*', 'Location', 'northwest'); end
    end
    xlabel('Time [s]');

    f2 = figure('Name', 'Queues and deliveries', 'Position', [150 150 800 600]);
    subplot(2, 1, 1);  hold on;
    plot(Lt, Lq(:, 1), 'Color', cA, 'LineWidth', 1.4);
    plot(Lt, Lq(:, 2), 'Color', cB, 'LineWidth', 1.4);
    for a = 1:3, plot(a * PHASE_LEN * [1 1], [0 max(5, max(Lq(:)))], ':', 'Color', [.5 .5 .5]); end
    ylabel('Packages waiting');  grid on;  legend('pickup q1', 'relay q2', 'Location', 'northwest');
    title(sprintf('Queues (%s)', MODE));
    subplot(2, 1, 2);
    plot(Lt, Ld, 'LineWidth', 1.6);  grid on;
    ylabel('Delivered (cumulative)');  xlabel('Time [s]');

    if SAVE_FIGS
        if exist('robotarium_figures', 'dir') ~= 7, mkdir('robotarium_figures'); end
        saveas(f1, fullfile('robotarium_figures', sprintf('relay_roles_%s.png', MODE)));
        saveas(f2, fullfile('robotarium_figures', sprintf('relay_queues_%s.png', MODE)));
    end
end