%% ==========================================================================
%% MASTER EXECUTION PIPELINE: IPMSM FOC & HCA SYSTEM
%% ==========================================================================
clc; clear; close all;

% Path Initialization
addpath(genpath(pwd));

%% INTERACTIVE MODE SELECTION
fprintf('==========================================================\n');
fprintf('    IPMSM DRIVE SYSTEM MASTER EXECUTION PIPELINE          \n');
fprintf('==========================================================\n');
fprintf(' [1] Run Standalone Baseline FOC Only\n');
fprintf(' [2] Run Advanced FOC + HCA (Using Existing Pre-tuned Gains)\n');
fprintf(' [3] Run Comparative Analysis (Automated Sequential Run & Plot)\n');
fprintf(' [4] Run 4D Multi-Variable HCA Optimization Loop (Heavy Task)\n');
fprintf('----------------------------------------------------------\n');

execution_mode = input('Select Execution Mode [1-4]: ');
fprintf('==========================================================\n\n');

%% PIPELINE EXECUTION

switch execution_mode
    case 1
        fprintf('Executing Mode 1: Standalone Baseline FOC Only...\n');
        run('scripts/foc_matlab.m');
        
        fprintf('Running Simulink Model: foc_simulation.slx...\n');
        sim_out_foc = sim('models/foc_simulation.slx', 'SimulationMode', 'normal');
        
        % Assign data to base workspace
        assignin('base', 'Iabc_FOC', sim_out_foc.Iabc_FOC);
        assignin('base', 'Te_FOC_data', sim_out_foc.Te_FOC);
        assignin('base', 'rpm_FOC_data', sim_out_foc.rpm_FOC);
        
        fprintf('Baseline FOC simulation completed successfully.\n');

    case 2
        fprintf('Executing Mode 2: Advanced FOC + HCA (Without Optimization)...\n');
        run('scripts/foc_hca.m');
        
        fprintf('Running Simulink Model: foc_hca_simulink.slx...\n');
        sim_out_hca = sim('models/foc_hca_simulink.slx', 'SimulationMode', 'normal');
        
        % Assign data to base workspace
        assignin('base', 'Iabc_HCA', sim_out_hca.Iabc_HCA);
        assignin('base', 'Te_HCA_data', sim_out_hca.Te_HCA);
        assignin('base', 'rpm_HCA_data', sim_out_hca.rpm_HCA);
        
        fprintf('Advanced FOC + HCA simulation completed successfully.\n');

    case 3
        fprintf('Executing Mode 3: Comparative Analysis Pipeline...\n');
        
        % --- Part 1: Baseline FOC ---
        fprintf('\n--- Part 1/2: Running Baseline FOC ---\n');
        run('scripts/foc_matlab.m');
        sim_out_foc = sim('models/foc_simulation.slx', 'SimulationMode', 'normal');
        
        % Push to base workspace
        assignin('base', 'Iabc_FOC', sim_out_foc.Iabc_FOC);
        assignin('base', 'Te_FOC_data', sim_out_foc.Te_FOC);
        assignin('base', 'rpm_FOC_data', sim_out_foc.rpm_FOC);
        
        % --- Part 2: FOC + HCA ---
        fprintf('\n--- Part 2/2: Running FOC + HCA (Pre-tuned Gains) ---\n');
        run('scripts/foc_hca.m');
        sim_out_hca = sim('models/foc_hca_simulink.slx', 'SimulationMode', 'normal');
        
        % Push to base workspace
        assignin('base', 'Iabc_HCA', sim_out_hca.Iabc_HCA);
        assignin('base', 'Te_HCA_data', sim_out_hca.Te_HCA);
        assignin('base', 'rpm_HCA_data', sim_out_hca.rpm_HCA);
        
        % --- Part 3: Trigger Benchmarking ---
        fprintf('\n--- Generating Comparative Analysis & FFT Plots ---\n');
        run('scripts/foc_hca_comparison.m');

    case 4
        fprintf('Executing Mode 4: Heavy 4D Multi-Variable HCA Optimization Loop...\n');
        fprintf('Warning: This process involves iterative simulations and may take a long time.\n');
        run('optimization/run_hca_4d_optimization.m');

    otherwise
        error('Invalid execution mode selected! Please restart and enter a value between 1 and 4.');
end