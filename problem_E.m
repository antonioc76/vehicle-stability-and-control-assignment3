clear all
X0 = [deg2rad(12);0];

[t_ol, X_ol] = ode45(@(t, X) open_loop(X, t), [0, 240], X0);

for i = 1:numel(t_ol)
    [~, u_ol(i)] = open_loop(X_ol(i, :).', t_ol(i));
end

[t_P, X_P] = ode45(@(t, X) P_controlled(X, t), [0, 240], X0);

for i = 1:numel(t_P)
    [~, U_P(i)] = P_controlled(X_P(i, :).', t_P(i));
end

[t_PD, X_PD] = ode45(@(t, X) PD_controlled(X, t), [0, 240], X0);

for i = 1:numel(t_PD)
    [~, U_PD(i)] = PD_controlled(X_PD(i, :).', t_PD(i));
end

[t_PD_lim, X_PD_lim] = ode45(@(t, X) PD_controlled_lim(X, t), [0, 240], X0);

for i = 1:numel(t_PD_lim)
    [~, U_PD_lim_cmd(i), U_PD_lim_act(i)] = PD_controlled_lim(X_PD_lim(i, :).', t_PD_lim(i));
end

f = figure;

tl = tiledlayout(f, 3, 1);

ax = nexttile(tl);

c = ["red", "yellow", "green", "blue", "magenta", 'black'];

hold(ax, 'on')
grid (ax, 'on')
plot(ax, t_ol, X_ol(:,1), LineWidth=1.5, Color=c(1));
plot(t_P, X_P(:,1), LineWidth=1.5, Color=c(2));
plot(t_PD, X_PD(:, 1), LineWidth=1.5, Color=c(3));
plot(t_PD_lim, X_PD_lim(:,1), LineWidth=1.5, Color=c(4));
xlabel("Time (s)")
ylabel("$\theta$ Error", 'Interpreter', 'latex');

ax = nexttile(tl);

hold(ax, 'on');
grid(ax, 'on');
plot(ax, t_ol, X_ol(:,2), LineWidth=1.5, Color=c(1));
plot(t_P, X_P(:,2), LineWidth=1.5, Color=c(2));
plot(t_PD, X_PD(:,2), LineWidth=1.5, Color=c(3));
plot(t_PD_lim, X_PD_lim(:,2), LineWidth=1.5, Color=c(4));
xlabel("Time (s)");
ylabel('$\dot{\theta}$ Error', 'Interpreter', 'latex');

ax = nexttile(tl);

hold(ax, 'on');
grid(ax, 'on');
plot(ax, t_ol, u_ol(:), LineWidth=1.5, Color=c(1), DisplayName='open loop');
plot(t_P, U_P(:), LineWidth=1.5, Color=c(2), DisplayName='P controlled');
plot(t_PD, U_PD(:), LineWidth=1.5, Color=c(3), DisplayName='PD controlled (ideal)');
plot(t_PD_lim, U_PD_lim_act(:), LineWidth=1.5, Color=c(4), DisplayName='PD Controlled actual');
plot(t_PD_lim, U_PD_lim_cmd(:), LineWidth=1.5, LineStyle='--', Color=c(5), DisplayName='PD Controlled commanded');

yline(-0.075, Color=c(6), DisplayName='u_{min}')
yline(0.075, Color=c(6), DisplayName='u_{max}')
xlabel("Time (s)");
ylabel("u")
legend(location='eastoutside')

ax = findall(gcf, 'type', 'axes');
xlim(ax, [0 240])

%% find ts2p

ts2p_ideal = t_PD(find(abs(X_PD(:, 1)) >= 0.02 * X_PD(1, 1), 1, 'last'))
ts2p_limited = t_PD_lim(find(abs(X_PD_lim(:, 1)) >= 0.02 * X_PD_lim(1, 1), 1, 'last'))

%% find maximum fractional opposite-side overshoots

M_ideal = abs ( min( X_PD(X_PD(:, 1) < 0)) / X_PD(1,1) ) 
M_limited = abs ( min( X_PD_lim(X_PD_lim(:, 1) < 0)) / X_PD_lim(1,1) )

function [Xdot, u] = open_loop(X, t)
    A = [0, 1;
        0, 0];

    u = 0;

    Xdot = A * X;
end

function [Xdot, u] = P_controlled(X, t)
    Kp = 0.9;

    I = 160;

    A = [0, 1;
        0, 0];

    B = [0; 1/I];

    u = [-Kp, 0] * X;

    Xdot = A*X + B*u;
end

function [Xdot, u] = PD_controlled(X, t)
    Kp = 0.9;

    Kd = 14.4;
    
    I = 160;
    
    A = [0, 1;
        0, 0];
    
    B = [0; 1/I];
    
    u = [-Kp, -Kd] * X;
    
    Xdot = A*X + B*u;
end

function [Xdot, u_cmd, u_act]  = PD_controlled_lim(X, t)
    u_max = 0.075;
    
    Kp = 0.9;
    
    Kd = 14.4;
    
    I = 160;
    
    A = [0, 1;
        0, 0];
    
    B = [0; 1/I];
    
    u_cmd = [-Kp, -Kd] * X;
    
    u_act = min(max(u_cmd, -u_max), u_max);
    
    Xdot = A*X + B*u_act;
end

