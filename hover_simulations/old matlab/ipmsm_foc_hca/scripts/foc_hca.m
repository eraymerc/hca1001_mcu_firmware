%% --- PMSM System Parameters (Arçelik IPMSM) ---
% Run the code to save the parameters in the workspace to make the Simulink
% able to pull. Clear the workspace if needed.

%% DESIRED SPEED
pmsm.rpm = 3000;

%% 1. Electrical Parameters
pmsm.Rs = 3.1;          % Stator Resistance (Ohm)
pmsm.Ld = 15.7e-3;      % d-axis Inductance (H)
pmsm.Lq = 19.7e-3;      % q-axis Inductance (H)
pmsm.Flux = 99e-3;      % Flux Linkage (Wb)
pmsm.Pairs = 4;         % Pole Pairs

% 2. Mechanical Parameters - Change the values to simulate different size of hoops
pmsm.J = 0.0014;        % Inertia (kg.m^2) 0.0014 -> gathered from producer
pmsm.B = 5e-5;          % Viscous Damping
pmsm.Tf = 0;            % Static Friction

% 3. System Constraints
pmsm.I_max = 6.5;       % Max Current (A)
pmsm.V_dc = 310;        % DC Link Voltage (V)
pmsm.T_s = 1e-6;        % Solver Sample Time
pmsm.T_ctrl = 1e-4;     % Control Loop (10 kHz)

% 4. HCA Parameters
pmsm.Fe = (pmsm.rpm*pmsm.Pairs)/60;     % Electrical Frequency (Hz)
pmsm.Ns = (1/pmsm.T_ctrl)/pmsm.Fe;      % Window Samples of HCA
pmsm.H = 7;                             % Max harmonic order to track(3, 5, 7)

%% --- PI Controller Tuning ---

% A. Current Loop (Inner Loop) - Pole-Zero Cancellation
Current_BW = ((1/pmsm.T_ctrl)/25) * (2*pi); % Bandwidth

Kp_d = pmsm.Ld * Current_BW;
Ki_d = pmsm.Rs * Current_BW;
Kp_q = pmsm.Lq * Current_BW;
Ki_q = pmsm.Rs * Current_BW;

% B. Speed Loop (Outer Loop) - Symmetric Optimum

Sigma = (1 / Current_BW) + pmsm.T_ctrl;
SO_a = 4;                               % 3 -> Faster, 4 -> More Robust
Kp_spd = pmsm.J / (SO_a * Sigma);
Ti_spd = (SO_a^2) * Sigma;
Ki_spd = Kp_spd / Ti_spd;

%% HCA PI Tuning

% Indices 1 to H+1 represent harmonics 0 to H
Kp_hca = zeros(pmsm.H + 1, 1);
Ki_hca = zeros(pmsm.H + 1, 1);

% Integral gains
Ki_hca(4) = 0.50 * exp(1j*1.53);
Ki_hca(6) = 5.3750 * exp(1j*1.7563);
Ki_hca(8) = 5.00 * exp(1j*1.75);

% Proportional gains
Kp_hca(4) = 0.050 * exp(1j*1.53);
Kp_hca(6) = 0.5375 * exp(1j*1.7563);
Kp_hca(8) = 0.50 * exp(1j*1.75);

% Initial condition for the HCA Integrator
DIS = 0;

%% Standalone variables for HCA subsystem blocks
Ns = pmsm.Ns;        % Window size = 50
Ts = pmsm.T_ctrl;    % Sample time = 0.0001
H  = pmsm.H;         % Max harmonic number = 7
Kp = Kp_hca;         % Complex proportional gains 
Ki = Ki_hca;         % Complex integral gains 

%% --- RESULTS DISPLAY ---

fprintf('\n==========================================================\n');
fprintf('       PMSM MTPA CONTROL SYSTEM DESIGN PARAMETERS         \n');
fprintf('==========================================================\n');
fprintf('Target Speed      : %8.0f RPM\n', pmsm.rpm);
fprintf('Electrical Freq   : %8.2f Hz\n', pmsm.Fe);
fprintf('HCA Window (Ns)   : %8.0f Samples\n', pmsm.Ns);
fprintf('Current Loop BW   : %8.2f Hz\n', Current_BW/(2*pi));
fprintf('----------------------------------------------------------\n');
fprintf(' [LOOP]         [Kp]              [Ki]          [Method]\n');
fprintf(' d-Current : %12.6f    %12.6f    (P-Z)\n', Kp_d, Ki_d);
fprintf(' q-Current : %12.6f    %12.6f    (P-Z)\n', Kp_q, Ki_q);
fprintf(' Speed     : %12.6f    %12.6f    (SO, a=%.1f)\n', Kp_spd, Ki_spd, SO_a);
fprintf('----------------------------------------------------------\n');
fprintf(' [HCA GAINS]    [Order]           [Magnitude]   [Phase (rad)]\n');
fprintf(' Harmonic 3:    Index 4           %12.6f    %12.6f\n', abs(Ki_hca(4)), angle(Ki_hca(4)));
fprintf(' Harmonic 5:    Index 6           %12.6f    %12.6f\n', abs(Ki_hca(6)), angle(Ki_hca(6)));
fprintf(' Harmonic 7:    Index 8           %12.6f    %12.6f\n', abs(Ki_hca(8)), angle(Ki_hca(8)));
fprintf('==========================================================\n\n');