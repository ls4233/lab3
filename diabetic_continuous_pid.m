% Diabetic model constants
beta  = 10;
eta   = 4.641;
gam   = 25;
R0    = 2.5;
E     = 2.5e-3;
S     = 1.14e-3;
kq    = 0.026;
Imax  = 0.93;
alpha = 1e4;
ki    = 0.06;

% Simulation setup
dt = 1; % Minutes
t_end = 800;          
t = 0:dt:t_end;
N = length(t);

% Preallocate arrays
Q = zeros(1, N);
G = zeros(1, N);
I = zeros(1, N);
U = zeros(1, N);

% Initial conditions
Q(1) = 0;
G(1) = 162.96;    
I(1) = 11.26;   
D_meal = 1000; % 15000mg total, 1000mg per minute/dt step
D_rest = 0;
D_bolus = 15.5;
t_bolus = [10];
basalRate = 0.5;
deliverBasal = 1; % Default 0, True is 1

% Init PID variables
glucose_error = 0;
sum_glucose_error = 0;
P_pid = 0.06; % To tune
I_pid = 0.0004;
D_pid = 0.09;

% Insulin variables
pump_storage = inf;

% Iterate using Euler
for k = 1:N-1
    
    % Set D
    if (k > 10) && (k < 25)
        D = D_meal;
    else
        D = D_rest;
    end
    
    % Apply bolus
    if ismember(k, t_bolus)
        I(k) = I(k) + D_bolus;
    end

    if (deliverBasal) == 1 && k > t_bolus[1]
        I(k) = I(k) + basalRate;
    end

    % Compute derivatives at current step
    dQdt = ((-beta * Q(k)) + (eta * D)) / (gam^2 + Q(k)^2);
    dIdt = Imax * (G(k)^2 / (alpha + G(k)^2)) - (ki * I(k));
    dGdt = R0 - (E + (S * I(k))) * G(k) + (kq * Q(k));

    % Calculate error variables
    prev_glucose_error = glucose_error;
    glucose_error = G(k) - G(1);
    sum_glucose_error = sum_glucose_error + glucose_error;
    deriv_glucose_error = (glucose_error - prev_glucose_error)/dt;

    % Bound pid with 0, maximum insulin rate
    pid_raw = P_pid*glucose_error + I_pid*sum_glucose_error + D_pid*deriv_glucose_error;
    pid = max(0, pid_raw); 
    pump_storage = pump_storage - pid;
    if pump_storage < 0
        pid = 0;
    end
    U(k) = pid;

    % If only plotting boluses
    pid = 0; 

    % Update states using Euler's method
    Q(k+1) = Q(k) + dt * dQdt;
    G(k+1) = G(k) + dt * dGdt;
    I(k+1) = I(k) + dt * (dIdt + pid);
end


% --- Subplot 1: Glucose ---
subplot(2,1,1);
plot(t, G, 'b', 'LineWidth', 1.5);
xlabel('Time (min)');
ylabel('Glucose (mg/dL)');
title('Diabetic Glucose');
grid on;

% --- Subplot 2: Insulin ---
subplot(2,1,2);
plot(t, I, 'r', 'LineWidth', 1.5);
xlabel('Time (min)');
ylabel('Insulin (units)');
title('Diabetic Insulin');
grid on;

% Optional shared title
sgtitle('Glucose–Insulin Dynamics (15g meal, bolus + basal rate at meal start)');

%{
% Plot results
figure;
plot(t, Q, 'r', 'LineWidth', 1.5); hold on;
plot(t, G, 'b', 'LineWidth', 1.5);
plot(t, I, 'g', 'LineWidth', 1.5);
xlabel('Time (min)');
ylabel('State values');
legend('Q','G','I');
title('Diabetic model of Q, G, I system with 15g meal');
grid on;
%}