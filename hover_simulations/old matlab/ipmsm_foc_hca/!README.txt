==========================================================================
IPMSM DRIVE SYSTEM: FIELD-ORIENTED CONTROL (FOC) WITH HARMONIC CONTROL ARRAY (HCA)
==========================================================================

PROJECT OVERVIEW
--------------------------------------------------------------------------
This repository contains a high-performance Interior Permanent Magnet Synchronous 
Machine (IPMSM) drive system implemented in MATLAB/Simulink. The project encompasses 
a complete development cycle from a baseline Field-Oriented Control (FOC) architecture 
to an advanced vector control scheme equipped with a Harmonic Control Array (HCA) 
to eliminate inverter dead-time non-idealities and reduce torque/RPM ripples.

THEORETICAL BACKGROUND AND REFERENCE
--------------------------------------------------------------------------
The control methodology, machine parameters, and structural constraints are designed 
based on the following IEEE publication:

Reference: "A Comprehensive Methodology of Field-Oriented Control Design With 
Parameter Variation Analysis for Interior Permanent Magnet Synchronous Machine Drives"

DOI/Link: https://ieeexplore.ieee.org/document/11006990

Implementation Target: The drive system strictly implements the "Case 1" nominal 
parameters and control constraints outlined in the reference paper.

REPOSITORY STRUCTURE
--------------------------------------------------------------------------
ipmsm-foc-hca/
│
├── README.txt                # Project documentation and execution flow
├── LICENSE.txt               # MIT Academic License
├── main_pipeline.m           # Master execution script for automated runs
│
├── models/                   # MATLAB/Simulink Model Files (.slx)
│   ├── foc_simulation.slx    # Baseline FOC drive system model
│   └── foc_hca_simulink.slx  # Advanced FOC + HCA drive system model
│
├── scripts/                  # Initialization and Post-Processing Scripts (.m)
│   ├── foc_matlab.m          # Machine parameters and baseline PI loop tuning
│   ├── foc_hca.m             # Harmonic control initialization and complex gains array
│   └── foc_hca_comparison.m  # Steady-state FFT, THD, torque, and RPM ripple benchmarking
│
├── optimization/             # Optimization Layer
│   └── run_hca_4d_optimization.m # 4D Multi-variable HCA parameter optimization loop
│
└── data/                     # Signal Editor Trajectories and Profiles (.mat)
    ├── 3krpm_forward_reverse.mat # High-speed dynamic speed reference trajectory
    └── torque_load_unload.mat    # Slew-rate constrained load disturbance profile

CONTROL ARCHITECTURE TECHNICAL FEATURES
--------------------------------------------------------------------------
1. Core Control Layer (Baseline FOC)
* Optimization: Maximum Torque Per Ampere (MTPA) tracking trajectory handles the 
  reference current allocation (Id, Iq) to exploit the reluctance torque.
* Decoupling Strategy: State feed-forward decoupling matrix eliminates the nonlinear 
  cross-coupling back-EMF voltage terms between the d-axis and q-axis.
* Inner Current Loops (Id, Iq): Track references via Pole-Zero Cancellation based on 
  nominal Ld, Lq, and Stator Resistance (Rs) parameters.
* Outer Speed Loop: Tuned via Symmetric Optimum (SO) criterion with a robustness 
  coefficient factor (a = 4) for optimal phase margin and load disturbance rejection.

2. Harmonic Suppression Layer (HCA)
* Target Orders: Tracks and suppresses the 5th, and 7th order voltage distortions 
  caused by inverter dead-time non-idealities.
* Controller Structure: Implements complex Proportional-Integral (PI) controller 
  gain arrays (Kp_hca, Ki_hca) operating in the synchronous frame of the target order.
* Configuration Parameters: Signal processing window size (Ns) dynamically maps to 
  the stator fundamental electrical frequency (Fe).

3. 4D Multi-Variable Optimization Algorithm
* Script Location: optimization/run_hca_4d_optimization.m
* Variables: Simultaneously optimizes 4 parameters: phase angles (theta5, theta7) and 
  magnitudes (mag5, mag7) of the complex integral gains for the 5th and 7th harmonics.
* Cost Function: Minimizes Phase A current Total Harmonic Distortion (THD) under 
  steady-state condition.
* Constraints: Penalizes peak current limits strictly if Stator Max Current 
  (I_max = 6.5A) constraint is violated.
* Crash Recovery Mechanism: Includes an automated backup process saving state vectors 
  to hca_4d_checkpoint.mat at every step to prevent data loss against system interruptions.
* Speedup: Runs in Simulink Fast Restart mode to eliminate model compilation overhead 
  across iterations.

EXECUTION FLOW (How to Run)
--------------------------------------------------------------------------
OPTION 1: AUTOMATED EXECUTION (via Master Pipeline)
1. Open MATLAB and set the repository root directory as the current folder.
2. Run the master pipeline script via Command Window:
   run('main_pipeline.m');
3. An interactive menu will appear in the Command Window. Type the integer 
   corresponding to your desired execution mode and press Enter:
   
   Enter [1]: Standalone Baseline FOC Only (Runs baseline and exports data)
   Enter [2]: Advanced FOC + HCA Only (Runs HCA with pre-tuned workspace gains, NO optimization)
   Enter [3]: Automated Comparative Analysis (Runs Mode 1 and Mode 2 sequentially, then auto-plots benchmarks)
   Enter [4]: Heavy 4D Multi-Variable Optimization Loop (Executes the tuning routine independently)

OPTION 2: MANUAL EXECUTION & COMPARISON (via Simulink GUI)
If you prefer to inspect, modify, and run the models directly within the 
Simulink Graphical User Interface (GUI), follow these strict operational steps:

Step 1: Baseline FOC Run
1. Run the initialization script via the Command Window: run('scripts/foc_matlab.m')
2. Open the model: 'models/foc_simulation.slx'
3. Set the desired Stop Time (e.g., 1.0s or 2.5s) and click the green "Run" button.
4. Export baseline dataset to the workspace by executing the following commands in the Command Window:
   Iabc_FOC = out.Iabc_FOC;
   Te_FOC_data = out.Te_FOC;
   rpm_FOC_data = out.rpm_FOC;

Step 2: Advanced FOC + HCA Run
1. Run the HCA initialization script via the Command Window: run('scripts/foc_hca.m')
   (Optional: If you want to optimize parameters first, run 'optimization/run_hca_4d_optimization.m')
2. Open the model: 'models/foc_hca_simulink.slx'
3. Ensure the Stop Time matches Step 1 and click the green "Run" button.
4. Export HCA dataset to the workspace by executing the following commands in the Command Window:
   Iabc_HCA = out.Iabc_HCA;
   Te_HCA_data = out.Te_HCA;
   rpm_HCA_data = out.rpm_HCA;

Step 3: Trigger Manual Benchmarking
Once both simulation blocks are executed and their respective data variables are mapped into 
the MATLAB Base Workspace, run the post-processing script to generate the FFT, THD, and ripple analysis plots:
run('scripts/foc_hca_comparison.m');

MONITORING AND VISUALIZATION
--------------------------------------------------------------------------
Scope Subsystem Output
Both models contain an isolated "Scope Subsystem" routing the primary state vectors:
* d-q Current Scope: Transient and steady-state tracking of Id and Iq components 
  against references (Id_ref, Iq_ref).
* Magnitude of Currents: Monitors total stator current space vector length calculated 
  as sqrt(Id^2 + Iq^2) against the structural boundary limit (6.5A).
* Angle and Velocity: Displays Mechanical Angle, Electrical Angle (converted to degrees), 
  and Angular Velocity (w).
* IPMSM 3-Phase Scope: Tracks phase voltages (Vabc) and currents (Iabc) directly 
  within the stationary reference frame.
* Torque Analysis: Real-time benchmarking of electromagnetic generated torque 
  (Te_generated) against shaft torque load disturbances (Te).

External Scopes
* RPM Scope: Positioned on the main model root layer to trace continuous mechanical 
  speed tracking in RPM.
* Controller Internal Scopes: Followed up inside the FOC block to check saturation 
  and voltage limitation margins.

TEST SCENARIOS AND CONDITIONS
--------------------------------------------------------------------------
* Soft Start Scenario: Evaluates startup performance utilizing a 0.5 s ramp reference, 
  saturated at desired command speed under no-load condition (Total Simulation Time: 1.0 s).
* Load Disturbance Scenario: Implements a sudden "Torque Load/Unload" step transition 
  via the Signal Editor to verify the speed regulator's disturbance rejection and HCA 
  stability under heavy transient boundaries (Recommended Simulation Time: 2.5 s).

DEVELOPER & ACADEMIC INFO
--------------------------------------------------------------------------
Authors: Egemen ÖRNEKLİ & Gökhan Dağ
Email: egemenornekli@rnlabs.dev & gokhandag@gmail.com
Technical Focus: Power Electronics, Motor Control Systems
==========================================================================