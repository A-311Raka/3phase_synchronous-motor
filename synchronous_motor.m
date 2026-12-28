
% Three-phase synchronous motor
% Cylindrical rotor, Ra neglected, infinite bus

clear; clc; close all;

%% Graph appearance (white background)
set(groot,'defaultFigureColor','w');
set(groot,'defaultAxesColor','w');
set(groot,'defaultAxesXColor','k');
set(groot,'defaultAxesYColor','k');
set(groot,'defaultTextColor','k');

%% Motor parameters
Vph = 415/sqrt(3);    % Phase voltage (V)
f = 50;               % Frequency (Hz)
poles = 4;            % Number of poles
Xs = 3;               % Synchronous reactance (ohm/phase)

ws = 4*pi*f/poles;    % Synchronous mechanical speed (rad/s)

%% PART 1: V-CURVES

P = [0 12.5e3 25e3 50e3];  % Load in watts
E = linspace(100,450,1401); % Excitation EMF per phase

Ia = nan(numel(P),numel(E));
pf = Ia;

for k = 1:numel(P)

    s = P(k)*Xs./(3*Vph*E);

    ok = s <= 1;  % Stable operating region

    d = asin(s(ok));

    % Armature current phasor
    I = (Vph - E(ok).*exp(-1j*d))/(1j*Xs);

    Ia(k,ok) = abs(I);
    pf(k,ok) = cos(angle(I));

    % Minimum armature current
    [Imin,n] = min(Ia(k,:),[],'omitnan');

    fprintf('P = %4.1f kW: min Ia = %5.1f A at E = %5.1f V\n',...
        P(k)/1e3,Imin,E(n));

end

%% EXCITATION EFFECT AT 50 kW

fprintf('\nEXCITATION ANALYSIS AT 50 kW\n');

for Et = [260 317.7 400]

    d = asin(50e3*Xs/(3*Vph*Et));

    I = (Vph - Et*exp(-1j*d))/(1j*Xs);

    Q = 3*Vph*imag(conj(I))/1e3;

    fprintf(['E = %5.1f V: delta = %4.1f deg, ',...
        'Ia = %5.1f A, PF = %.3f, Q = %6.1f kVAr\n'],...
        Et,d*180/pi,abs(I),cos(angle(I)),Q);

end

% Positive Q = motor absorbs reactive power (lagging)

%% PART 2: LOAD STEP 25 kW TO 50 kW
% Swing equation

J = 2;       % Moment of inertia (kg.m^2), assumed
D = 20;      % Damping coefficient, assumed

Ef = 317.7;

Tmax = 3*Vph*Ef/(Xs*ws);

% Load torque changes at t = 0.5 seconds
TL = @(t) (25e3 + 25e3*(t >= 0.5))/ws;

% x(1) = Load angle (electrical rad)
% x(2) = Rate of change of load angle

rhs = @(t,x) [x(2);
    ((poles/2)*(TL(t)-Tmax*sin(x(1)))-D*x(2))/J];

% Initial condition
x0 = [asin(25e3/ws/Tmax); 0];

opt = odeset('RelTol',1e-7,...
             'AbsTol',1e-9,...
             'MaxStep',1e-3);

[t,x] = ode45(rhs,[0 3],x0,opt);

delta = x(:,1)*180/pi;

% Final steady-state load angle
d_final = asin(50e3/ws/Tmax)*180/pi;

% Settling time (2% criterion)
outside = find(abs(delta-d_final)>0.02*abs(d_final),1,'last');

if isempty(outside)
    ts = 0;
elseif outside < length(t)
    ts = t(outside)-0.5;
else
    ts = NaN;  % Not settled within simulation duration
end

fprintf('\nLOAD STEP ANALYSIS\n');

fprintf('Initial load angle = %.1f deg\n',delta(1));
fprintf('Final load angle = %.1f deg\n',d_final);
fprintf('Peak load angle = %.1f deg\n',max(delta));
fprintf('Settling time (2%%) = %.2f s\n',ts);

fprintf('Pull-out power = %.1f kW\n',Tmax*ws/1e3);

%% PART 3: PLOTS

% Figure 1: V-curves

figure(1);

plot(E,Ia,'LineWidth',1.5);

grid on;
xlabel('Excitation EMF per phase (V)');
ylabel('Armature current (A)');
title('V-curves of Three-Phase Synchronous Motor');

legend('0 kW','12.5 kW','25 kW','50 kW',...
       'Location','best');

set(gca,'Color','w');

% Figure 2: Load-step response

figure(2);

plot(t,delta,'LineWidth',1.5);

grid on;
xlabel('Time (s)');
ylabel('Load angle (deg)');
title('Load Step Response: 25 kW to 50 kW');

set(gca,'Color','w');

%% PART 4: EXPORT GRAPHS

exportgraphics(figure(1),...
    'Synchronous_Motor_V_Curves.png',...
    'Resolution',300);

exportgraphics(figure(2),...
    'Synchronous_Motor_Load_Response.png',...
    'Resolution',300);

fprintf('\nBoth graphs exported successfully at 300 DPI!\n');
