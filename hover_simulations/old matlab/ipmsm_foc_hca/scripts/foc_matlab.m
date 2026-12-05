%% --- PMSM System Parameters (Arçelik IPMSM)(Pole-Zero Cancellation + Symmetric Optimum) ---
% Run the code to save the parameters in the workspace to make the Simulink
% able to pull. Clear the workspace if needed.

%% DESIRED SPEED
pmsm.rpm = 3000;

%% 1. Electrical Parameters
pmsm.Rs = 3.1;           % Stator Resistance (Ohm)
pmsm.Ld = 15.7e-3;       % d-axis Inductance (H)
pmsm.Lq = 19.7e-3;       % q-axis Inductance (H)
pmsm.Flux = 99e-3;       % Flux Linkage (Wb)
pmsm.Pairs = 4;          % Pole Pairs

% 2. Mechanical Parameters - Change the values to simulate different size of hoops
pmsm.J = 0.0014;         % Inertia (kg.m^2) 0.0014 -> gathered from producer
pmsm.B = 5e-5;           % Viscous Damping
pmsm.Tf = 0;             % Static Friction

% 3. System Constraints
pmsm.I_max = 6.5;        % Max Current (A)
pmsm.V_dc = 310;         % DC Link Voltage (V)
pmsm.T_s = 1e-6;         % Solver Sample Time
pmsm.T_ctrl = 1e-4;      % Control Loop (10 kHz)

%% --- PI Controller Tuning ---

% A. Current Loop (Inner Loop) - Pole-Zero Cancellation
Current_BW  = ((1/pmsm.T_ctrl)/25) * (2*pi); % Bandwidth

Kp_d        = pmsm.Ld * Current_BW;
Ki_d        = pmsm.Rs * Current_BW;
Kp_q        = pmsm.Lq * Current_BW;
Ki_q        = pmsm.Rs * Current_BW;

% B. Speed Loop (Outer Loop) - Symmetric Optimum
Sigma  = (1 / Current_BW) + pmsm.T_ctrl;
SO_a        = 4;                    % 3 -> Faster, 4 -> More Robust
Kp_spd      = pmsm.J / (SO_a * Sigma);
Ti_spd      = (SO_a^2) * Sigma;
Ki_spd      = Kp_spd / Ti_spd;

%% --- RESULTS DISPLAY ---
fprintf('\n==========================================================\n');
fprintf('       PMSM MTPA CONTROL SYSTEM DESIGN PARAMETERS         \n');
fprintf('==========================================================\n');
fprintf('Current Loop BW : %8.2f Hz\n', Current_BW/(2*pi));
fprintf('----------------------------------------------------------\n');
fprintf(' [LOOP]         [Kp]              [Ki]          [Method]\n');
fprintf(' d-Current : %12.6f    %12.6f    (P-Z)\n', Kp_d, Ki_d);
fprintf(' q-Current : %12.6f    %12.6f    (P-Z)\n', Kp_q, Ki_q);
fprintf(' Speed     : %12.6f    %12.6f    (SO, a=%d)\n', Kp_spd, Ki_spd, SO_a);
fprintf('==========================================================\n\n');