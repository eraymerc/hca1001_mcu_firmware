%% --- PMSM System Parameters (Arcelik IPMSM) - OPEN-LOOP V/f SURUS ---
% Acik cevrim V/f surus (FOC yok) + salinim sondurme.
% Simulink modelinden ONCE calistirin.
%% DESIRED SPEED
pmsm.rpm = 3000;
%% 1. Electrical Parameters
pmsm.Rs = 3.1;           % Stator Resistance (Ohm)
pmsm.Ld = 15.7e-3;       % d-axis Inductance (H)
pmsm.Lq = 19.7e-3;       % q-axis Inductance (H)
pmsm.Flux = 99e-3;       % Flux Linkage (Wb)
pmsm.Pairs = 4;          % Pole Pairs
%% 2. Mechanical Parameters
pmsm.J = 0.0014;         % Inertia (kg.m^2) - tek motor (FOC calismasiyla ayni)
% Deney seti (2 motor + kaplin + sensor) icin: 2*0.0014 + J_kaplin (~0.003)
pmsm.B = 5e-5;           % Viscous Damping
pmsm.Tf = 0;             % Static Friction
%% 3. System Constraints
pmsm.I_max = 6.5;        % Max Current (A)
pmsm.V_dc = 310;         % DC Link Voltage (V)
pmsm.T_s = 1e-6;         % Solver Sample Time
pmsm.T_ctrl = 1e-4;      % FOC'tan kalma, acik cevrimde kullanilmiyor

%% --- MODELDE KULLANILAN YARDIMCI DEGISKENLER ---
% Motor blogu icindeki Te_generated (tork) filtresi bu degiskeni kullaniyor.
% FOC script'indeki degerle ayni tutuldu.
Current_BW = ((1/1e-4)/25) * (2*pi);       % rad/s

%% --- OPEN-LOOP V/f PARAMETRELERI (DENEY SETI / ABB ACS355 ILE AYNI) ---
ol.V_nom    = 148;                          % Nominal gerilim (V, hat-hat RMS) -> ABB'de girilen deger
ol.fe_max   = 200;                          % Nominal frekans (Hz) -> 3000 rpm, 4 cift kutup
ol.P_nom    = 400;                          % Nominal guc (W) - bilgi amacli
ol.t_ramp   = 5.0;                          % 0 -> fe_max rampa suresi (s) -> deneydeki gibi
ol.I_boost  = 1.5;                          % Dusuk hizda Rs dusumunu karsilayan boost akimi (A)
ol.V_boost  = pmsm.Rs * ol.I_boost;         % Boost gerilimi (V, faz tepe); nominal frekansta sifira iner
ol.V_pk_nom = ol.V_nom * sqrt(2) / sqrt(3); % Nominal faz gerilimi tepe (V) ~ 120.8 V
ol.k_vf     = ol.V_pk_nom / ol.fe_max;      % V/f orani (V_tepe / Hz) ~ 0.604
ol.fsw      = 4e3;                          % PWM frekansi (Hz) -> ACS355 (2606) ve osiloskopta 4 kHz
ol.Vdc      = pmsm.V_dc;

%% --- YUK TORKU ---
% Modelde yuk girisindeki Constant blogunun icine ol.T_load yazin.
% Isaret kontrolu: kararli durumda Te_generated ~ +T_load olmali (model -1 gain iceriyor).
ol.T_load   = 0;                            % Nm - yuksuz. Tork sensorunden olcunce guncelleyin

%% --- SALINIM SONDURME (vf_vabc_stab blogu) ---
ol.Ts       = pmsm.T_s;                     % MATLAB Function blogunun sample time'i ile AYNI olmali
ol.Ks       = 0.01;                         % Hz/W. 0 -> saf V/f. Calisan aralik ~0.002...0.05; isaret POZITIF
ol.tau_hp   = 1/(2*pi*2);                   % Guc icin yuksek geciren filtre, ~2 Hz kesim

%% --- KONTROL AMACLI HESAPLAR ---
ol.V_pk_max = ol.V_pk_nom;                  % faz gerilimi tepe (V)
ol.m_max    = ol.V_pk_max / (ol.Vdc/2);     % modulasyon indeksi (Vdc/2'ye gore)

%% --- RESULTS DISPLAY ---
fprintf('\n==========================================================\n');
fprintf('            PMSM OPEN-LOOP V/f SURUS PARAMETRELERI         \n');
fprintf('==========================================================\n');
fprintf('Hedef hiz          : %8.1f rpm\n', pmsm.rpm);
fprintf('Elektriksel frekans: %8.1f Hz  (periyot %.2f ms)\n', ol.fe_max, 1e3/ol.fe_max);
fprintf('Nominal gerilim    : %8.1f V (hat-hat RMS)\n', ol.V_nom);
fprintf('Karsi EMK (3000rpm): %8.1f V (hat-hat RMS)\n', pmsm.Flux*2*pi*ol.fe_max*sqrt(3)/sqrt(2));
fprintf('V/f orani          : %8.4f V/Hz (tepe)\n', ol.k_vf);
fprintf('Faz gerilimi tepe  : %8.1f V\n', ol.V_pk_max);
fprintf('Modulasyon indeksi : %8.3f\n', ol.m_max);
fprintf('PWM frekansi       : %8.0f Hz\n', ol.fsw);
fprintf('Atalet (J)         : %8.4f kg.m^2\n', pmsm.J);
fprintf('Yuk torku          : %8.3f Nm\n', ol.T_load);
fprintf('Stabilizasyon Ks   : %8.3f Hz/W\n', ol.Ks);
fprintf('==========================================================\n\n');
if ol.m_max > 2/sqrt(3)
    warning('m > 1.155: SVPWM dogrusal bolgenin disinda (asiri modulasyon).');
end