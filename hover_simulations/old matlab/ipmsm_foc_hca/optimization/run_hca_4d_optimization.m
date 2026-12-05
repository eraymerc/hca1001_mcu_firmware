%% HCA 4-D OPTIMIZATION 

clc;
fprintf('==========================================================\n');
fprintf('    STARTING 4D MULTI-VARIABLE HCA OPTIMIZATION          \n');
fprintf('==========================================================\n');

model_name = 'foc_hca_simulink';
if ~bdIsLoaded(model_name)
    open_system(model_name);
end

% Load Checkpoint (Checkpoint file in case of matlab crash)
foc_hca; 

checkpoint_file = 'hca_4d_checkpoint.mat'; % Saves the last iteration

% RECOVERY MECHANISM

if exist(checkpoint_file, 'file')
    fprintf('CRASH DETECTED!\n');
    fprintf('Restarting from the Checkpoint!\n');
    load(checkpoint_file); 
    iter = iter_done;
    fprintf('Last values: t5=%.4f, t7=%.4f, m5=%.2f, m7=%.2f, Best Cost=%.4f\n\n', ...
        theta5, theta7, mag5, mag7, best_cost);
else
    fprintf('Starting from the beginning!\n');

    % Starting point 
    theta5 = 1.7500;          
    theta7 = 1.7500;          
    mag5   = 5.00;            
    mag7   = 5.00;            
    
    % Step sizes
    step_size_angle = 0.025;
    step_size_mag   = 0.50;   
    
    % Initial definitions
    best_cost = 1e6;          
    iter = 0;
end

% Stopping Criterion
min_step_angle = 0.005;       
max_iter = 50;                

dir_names = {'Center Point', ...
             'theta5 (+)', 'theta5 (-)', ...
             'theta7 (+)', 'theta7 (-)', ...
             'mag5 (+)',   'mag5 (-)', ...
             'mag7 (+)',   'mag7 (-)'};

% FAST RESTART for INFINITE LOOP
set_param(model_name, 'FastRestart', 'on');

try
    while step_size_angle >= min_step_angle && iter < max_iter
        iter = iter + 1;
        fprintf('\n##########################################################\n');
        fprintf('--- ITERATION %d/%d (Steps -> Angle: %.4f rad, Magnitude: %.4f) ---\n', ...
            iter, max_iter, step_size_angle, step_size_mag);
        fprintf('##########################################################\n\n');
        
        
        % Column: [d_t5, d_t7, d_m5, d_m7]
        directions = [
             0,  0,  0,  0;  % Center 
             1,  0,  0,  0;  % theta5 (+) 
            -1,  0,  0,  0;  % theta5 (-) 
             0,  1,  0,  0;  % theta7 (+) 
             0, -1,  0,  0;  % theta7 (-) 
             0,  0,  1,  0;  % mag5 (+) 
             0,  0, -1,  0;  % mag5 (-) 
             0,  0,  0,  1;  % mag7 (+) 
             0,  0,  0, -1;  % mag7 (-) 
        ];
        
        best_dir_idx = 1; 
        total_sims_in_iter = size(directions, 1);
        
        for d = 1:total_sims_in_iter

            % Skip the center in further iterations
            if d == 1 && best_cost < 1e5
                continue; 
            end
            
            t5_test = theta5 + directions(d, 1) * step_size_angle;
            t7_test = theta7 + directions(d, 2) * step_size_angle;
            m5_test = mag5   + directions(d, 3) * step_size_mag;
            m7_test = mag7   + directions(d, 4) * step_size_mag;
            
            % No reduction case
            if m5_test <= 0.1 || m7_test <= 0.1
                fprintf('   [Sim %d/%d] -> %s direction SKIPPED (No reduction!)\n', d, total_sims_in_iter, dir_names{d});
                continue;
            end
            
            % Update parameters 1/10 Ratio for Kp and Ki
            Ki_hca(6) = m5_test * exp(1j * t5_test);
            Kp_hca(6) = (m5_test * 0.1) * exp(1j * t5_test); 
            Ki_hca(8) = m7_test * exp(1j * t7_test);
            Kp_hca(8) = (m7_test * 0.1) * exp(1j * t7_test); 
            Ki = Ki_hca; Kp = Kp_hca;
            
            try
                
                simOut = sim(model_name);
                
                % Pull data
                try
                    Iabc_active = simOut.get('Iabc_HCA');
                catch
                    if isfield(simOut, 'Iabc_HCA')
                        Iabc_active = simOut.Iabc_HCA;
                    elseif isprop(simOut, 'out') && isfield(simOut.out, 'Iabc_HCA')
                        Iabc_active = simOut.out.Iabc_HCA;
                    else
                        error('Iabc_HCA not found!');
                    end
                end
                
                if isempty(Iabc_active), error('Iabc_active is empty.'); end
                
                t = Iabc_active.time;
                Fs = 1 / pmsm.T_s;
                values_HCA = squeeze(Iabc_active.signals.values);
                
                % Time Window
                idx_ss = t >= 1.05 & t <= 1.15; 
                Ia_HCA_ss = values_HCA(1, idx_ss)';
                
                idx_total = t >= 0.1;
                max_peak_current = max(abs(values_HCA(1, idx_total))); 
                
                % FFT & THD
                N_HCA = length(Ia_HCA_ss);
                Y_HCA = abs(fft(Ia_HCA_ss)) / N_HCA;
                f_HCA = (0:N_HCA-1) * Fs / N_HCA;
                
                [~, i1_HCA] = min(abs(f_HCA - 1 * pmsm.Fe));
                [~, i5_HCA] = min(abs(f_HCA - 5 * pmsm.Fe));
                [~, i7_HCA] = min(abs(f_HCA - 7 * pmsm.Fe));
                
                harm_orders = [3, 5, 7, 9, 11, 13];
                harm_HCA = zeros(1, length(harm_orders));
                for k = 1:length(harm_orders)
                    [~, ih_HCA] = min(abs(f_HCA - harm_orders(k) * pmsm.Fe));
                    harm_HCA(k) = 2 * Y_HCA(ih_HCA);
                end
                
                % THD percentage
                current_thd = 100 * sqrt(sum(harm_HCA.^2)) / (2 * Y_HCA(i1_HCA));
                
                % Simulation Cost
                cost_value = current_thd; 
                is_current_exceeded = false;
                if max_peak_current > pmsm.I_max
                    is_current_exceeded = true;
                    cost_value = current_thd + 1000 * (max_peak_current - pmsm.I_max)^2;
                end
                
                % RESULTS
                fprintf('==========================================================\n');
                fprintf('[Sim %d/%d] -> %s Direction Result:\n\n', d, total_sims_in_iter, dir_names{d});
                fprintf('=== Fundamental (%.0f Hz) ===\n', 1 * pmsm.Fe);
                fprintf('HCA      : %.4f A\n\n', 2 * Y_HCA(i1_HCA));
                fprintf('=== 5th Harmonic (%.0f Hz) ===\n', 5 * pmsm.Fe);
                fprintf('HCA      : %.4f A\n\n', 2 * Y_HCA(i5_HCA));
                fprintf('=== 7th Harmonic (%.0f Hz) ===\n', 7 * pmsm.Fe);
                fprintf('HCA      : %.4f A\n\n', 2 * Y_HCA(i7_HCA));
                fprintf('=== Total Harmonic Distortion ===\n');
                fprintf('HCA THD  : %.4f%%\n', current_thd); 
                fprintf('Peak Current : %.2f A\n', max_peak_current);
                
                if is_current_exceeded
                    fprintf('MAX CURRENT LIMIT EXCEEDED! PENALTY!\n');
                end
                fprintf('==========================================================\n\n');
                
            catch ME
                fprintf('   [Sim %d/%d] -> %s direction skipped! Error: %s\n\n', d, total_sims_in_iter, dir_names{d}, ME.message);
                cost_value = 1e6; 
            end
            
            % Best value of cost
            if cost_value < best_cost
                best_cost = cost_value;
                best_dir_idx = d;
            end
            
            % Clear memory to prevent matlab crashes
            clear simOut values_HCA Ia_HCA_ss Y_HCA Iabc_active current_thd cost_value is_current_exceeded;
            close all hidden; 
        end
        
        % Decision
        fprintf('>>> 4-D Decision: ');
        if best_dir_idx == 1
            step_size_angle = step_size_angle / 2;
            step_size_mag   = step_size_mag / 2;
            fprintf('No reduction in THD. Halves the steps.\n');
        else
            theta5 = theta5 + directions(best_dir_idx, 1) * step_size_angle;
            theta7 = theta7 + directions(best_dir_idx, 2) * step_size_angle;
            mag5   = mag5   + directions(best_dir_idx, 3) * step_size_mag;
            mag7   = mag7   + directions(best_dir_idx, 4) * step_size_mag;
            fprintf('Better result found! New best cost: %.4f\n', best_cost);
        end
        
        fprintf('Center point -> t5: %.4f rad, t7: %.4f rad | m5: %.4f, m7: %.4f\n', theta5, theta7, mag5, mag7);
        
        % State backup
        iter_done = iter;
        save(checkpoint_file, 'theta5', 'theta7', 'mag5', 'mag7', 'step_size_angle', 'step_size_mag', 'best_cost', 'iter_done');
        fprintf('Iteration saved: %s\n\n', checkpoint_file);
        
        % Cache clear
        set_param(model_name, 'FastRestart', 'off');
        set_param(model_name, 'FastRestart', 'on');
    end

catch ME
    set_param(model_name, 'FastRestart', 'off');
    rethrow(ME);
end

% Clear memory and close infinite loop 
set_param(model_name, 'FastRestart', 'off');
if exist(checkpoint_file, 'file')
    delete(checkpoint_file); 
end

fprintf('==========================================================\n');
fprintf('          4D OPTIMIZATION COMPLETED SUCCESSFULLY          \n');
fprintf('==========================================================\n');
fprintf('Optimized theta5 : %8.4f rad (%6.2f deg)\n', theta5, rad2deg(theta5));
fprintf('Optimized theta7 : %8.4f rad (%6.2f deg)\n', theta7, rad2deg(theta7));
fprintf('Optimized Ki_hca5: %8.4f (Kp_hca5: %.4f)\n', mag5, mag5*0.1);
fprintf('Optimized Ki_hca7: %8.4f (Kp_hca7: %.4f)\n', mag7, mag7*0.1);
fprintf('BEST THD     : %8.4f %%\n', best_cost);
fprintf('==========================================================\n');