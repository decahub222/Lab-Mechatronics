function [A, B, Cpos, p] = lm_plant(nCarts)
%LM_PLANT Linear model of the Linear Masses bench with 1, 2 or 3 carriages.
%   [A, B, Cpos, p] = lm_plant(n)
%   State  x = [v1 .. vn, x1 .. xn]'  (velocities [m/s], positions [m])
%   Input  u = command in [-1, 1] (motor voltage = Vdc*u), acting on carriage 1
%   Output Cpos*x = positions [x1 .. xn]'
%   Chain: frame -k1- m1 -k2- m2 -k3- m3. Back-EMF damping added on carriage 1.
%   Parameters are the identified ones used in all the design scripts of 3.Controllers
%   (PolePlacement_*.m, LQR_*.m, LQG_*.m, LQG_*_3masse.m).

% Electrical / motor
p.R   = 0.698;    % [Ohm]  armature resistance
p.Kf  = 1.533;    % [N/A]  force constant
p.Kv  = 1.477;    % [Vs/m] back-EMF constant
p.Vdc = 24;       % [V]    supply
% Mechanical (carriage j: mass, viscous damping, spring on its left)
p.m = [0.709  0.5445  0.566];   % [kg]
p.c = [1.697  0.9604  1.03];    % [Ns/m]
p.k = [306.4  683.49  224];     % [N/m]  k1 frame-m1, k2 m1-m2, k3 m2-m3
p.Ts = 0.01;                    % [s] sample time of all the controllers

n = nCarts;
m = p.m(1:n);  c = p.c(1:n);  k = p.k(1:n);
c(1) = c(1) + p.Kf*p.Kv/p.R;    % back-EMF damping on carriage 1

K = zeros(n);                   % stiffness matrix
for j = 1:n
    K(j, j) = K(j, j) + k(j);
    if j > 1                    % spring k(j) between carriage j-1 and carriage j
        K(j-1, j-1) = K(j-1, j-1) + k(j);
        K(j-1, j)   = K(j-1, j) - k(j);
        K(j, j-1)   = K(j, j-1) - k(j);
    end
end
Mi = diag(1./m);
A = [-Mi*diag(c), -Mi*K;
     eye(n),      zeros(n)];
B = [p.Vdc*p.Kf/p.R/m(1); zeros(2*n-1, 1)];
Cpos = [zeros(n), eye(n)];
end
