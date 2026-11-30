clear all
clc
X0 = [deg2rad(12);0];

objs = findall(groot, '-property', 'LineWidth');
set(objs, 'LineWidth', 2.0);

[t_low, X_light] = ode45(@(t, X) PD_controlled_lim(X, t, .85), [0, 240], X0);
[t, X] = ode45(@(t, X) PD_controlled_lim(X, t, 1), [0, 240], X0);
[t_high, X_heavy] = ode45(@(t, X) PD_controlled_lim(X, t, 1.15), [0, 240], X0);

f = figure;
ax = axes(f); 

hold(ax, 'on');
grid(ax, 'on');

plot(t_low, X_light(:, 1), DisplayName='0.85 x I');
plot(t, X(:, 1), DisplayName='I');
plot(t_high, X_heavy(:,1), DisplayName='1.15 x I');

xlabel("Time (s)")
ylabel("$\theta$ Error", 'Interpreter', 'latex');

legend(location='northeast');

objs = findall(groot, '-property', 'LineWidth');
set(objs, 'LineWidth', 1.5);

%% find ts2p

ts2p_light = get_ts2p(t_low, X_light)
ts2p = get_ts2p(t, X)
ts2p_heavy = get_ts2p(t_high, X_heavy)

%% find maximum fractional opposite-side overshoots

M_light = get_M(X_light)
M = get_M(X)
M_heavy = get_M(X_heavy)

function M = get_M(X)
    M = abs ( min( X(X(:, 1) < 0)) / X(1,1) );
end

function ts2p = get_ts2p(t, X)
    ts2p = t(find(abs(X(:, 1)) >= 0.02 * X(1, 1), 1, 'last'));
end

function [Xdot, u_cmd, u_act]  = PD_controlled_lim(X, t, mod)
u_max = 0.075;

Kp = 0.9;

Kd = 14.4;

I = mod*160;

A = [0, 1;
    0, 0];

B = [0; 1/I];

u_cmd = [-Kp, -Kd] * X;

u_act = min(max(u_cmd, -u_max), u_max);

Xdot = A*X + B*u_act;
end