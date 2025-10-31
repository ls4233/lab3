% Non diabetic constants
beta = 20;
gam = 40;
eta = 4.086;
R0 = 2.1;
E = 1e-3;
S = 3.06e-3;
alpha = 1e4;
Imax = 0.28;
ki = 0.01;
kq = 0.098;

% Simulation setup
dt = 1; % Minutes     
t_end = 800;          
t = 0:dt:t_end;
N = length(t);

% Preallocate arrays
Q = zeros(1, N);
G = zeros(1, N);
I = zeros(1, N);

% Initial conditions
Q(1) = 0;
G(1) = 70.86;    
I(1) = 9.36;   
D_meal = 1000; % 15000mg total, 1000mg per minute/dt step
D_rest = 0;

% Iterate using Euler
for k = 1:N-1
    
    % Set D
    if (k > 10) && (k < 25)
        D = D_meal;
    else
        D = D_rest;
    end

    % Compute derivatives at current step
    dQdt = ((-beta * Q(k)) + (eta * D)) / (gam^2 + Q(k)^2);
    dGdt = R0 - (E + (S * I(k))) * G(k) + (kq * Q(k));
    dIdt = Imax * (G(k)^2 / (alpha + G(k)^2)) - (ki * I(k));

    % Update states using Euler's method
    Q(k+1) = Q(k) + dt * dQdt;
    G(k+1) = G(k) + dt * dGdt;
    I(k+1) = I(k) + dt * dIdt;
end

% Plot results
figure;
plot(t, Q, 'r', 'LineWidth', 1.5); hold on;
plot(t, G, 'b', 'LineWidth', 1.5);
plot(t, I, 'g', 'LineWidth', 1.5);
xlabel('Time (min)');
ylabel('State values');
legend('Q','G','I');
title('Non-Diabetic model of Q, G, I system with 15g meal');
grid on;