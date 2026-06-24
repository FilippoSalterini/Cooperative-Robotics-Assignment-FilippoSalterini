%% STUDENT: FILIPPO SALTERINI 4516129 
% Add paths
addpath('./simulation_scripts');
addpath('./tools');
addpath('./icat');
addpath('./robust_robot');
addpath('./tasks');
clc; clear; close all;

% Simulation parameters
dt       = 0.005;
endTime  = 55; % nominale 55
% Initialize robot model and simulator
robotModel = UvmsModel();          
sim = UvmsSim(dt, robotModel, endTime);
%tuning parameters
dist_threshold   = 1e-1; % tolleranza WorksP posizione [m] 10 cm
ang_threshold    = 0.1; % tolleranza wp orientamento [rad]
landing_altitude = 0.1; % parametro quota nom per atterraggio in metri
alt_threshold    = landing_altitude + 1e-2; % quota FASE3 ACT

% Goal position coincides with nodule center.
tool_threshold   = 0.15; %tool precisione
% Initialize Unity interface
unity = UnityInterface("127.0.0.1");
%initialize vehicle at the desired position and orient. wf
% robotModel.eta = [7.0, 36.0, -30, 0, 0, -0.5]'; %piu lontana per testare attivazione task
robotModel.eta = [10.0, 40.0, -35, 0.4, 0.3, pi]'; %STRESS

%stato iniziale e flag
missione_notificata = false;
% parameteri per garantire stabilita successo missione
stable_counter = 0;
stable_steps_required = round(2.0 / dt);

% Define tasks
task_vehicle = TaskVehicle();       
task_tool = TaskTool();
task_altitude = TaskAltitude();
task_jl = TaskJointLimits();
task_workspace = TaskVehicleXYAlign();
task_yaw = TaskVehicleAlignment();
task_land = TaskVehicleLand();
task_stop = TaskVehicleStop();
task_horizontal = TaskHorizontalAltitude();

task_set = {task_altitude, task_vehicle, task_jl, task_workspace, task_yaw, task_land, task_stop, task_tool, task_horizontal}; %log

% Define actions and add to ActionManager
actionManager = ActionManager(4.0);
% Azione Navigazione
actionManager.addAction({task_altitude,task_horizontal, task_vehicle, task_jl});
% Azione Landing
actionManager.addAction({task_horizontal, task_workspace, task_land, task_yaw, task_jl});
% Azione Manipolazione 
actionManager.addAction({task_stop, task_tool, task_jl});

actionManager.setCurrentAction(1, 0);

% Define desired positions and orientations (world frame)
% w_arm_goal_position = [10.5, 35.5, -36]';
% w_arm_goal_orientation = [0, 0, pi/2];
w_arm_goal_position = [12.2025, 37.3748, -39.8860]';
w_arm_goal_orientation = [0, pi, pi/2];
w_vehicle_goal_position = [10.5, 37.5, -38]';
% w_vehicle_goal_position = [10.5, 37.5, -42]'; % stress waypoint per controllo attivazione min attitude
w_vehicle_goal_orientation = [0, -0.06, 0.5];


% Set goals in the robot model
robotModel.setGoal(w_arm_goal_position, w_arm_goal_orientation, w_vehicle_goal_position, w_vehicle_goal_orientation);

% Initialize the logger
logger = SimulationLogger(ceil(endTime/dt)+1, robotModel, task_set);
logger.t_phase1 = endTime;
logger.t_phase2 = endTime;
current_phase = 1;

% Main simulation loop
for step = 1:sim.maxSteps
    % 1. Receive altitude from Unity
    robotModel.altitude = unity.receiveAltitude(robotModel);

    % Phase transition
 if current_phase == 1
    pos_err = norm(robotModel.eta(1:3) - w_vehicle_goal_position);
    ang_err = norm(VersorLemma(robotModel.wTv(1:3,1:3), robotModel.wTgv(1:3,1:3)));
    
    if pos_err < dist_threshold && ang_err < ang_threshold
        fprintf('\n[FSM] Waypoint raggiunto! pos_err=%.3f, ang_err=%.3f\n', pos_err, ang_err);
        current_phase = 2;
        actionManager.setCurrentAction(2, sim.time);
        fprintf('[FSM] t=%.1f -> Transizione a Fase 2 (Landing)\n', sim.time);
        logger.t_phase1 = sim.time;
    end

elseif current_phase == 2
    if mod(sim.loopCounter, round(1/sim.dt)) == 0
        fprintf('\n--- Fase 2 (Landing) | t=%.1f ---\n', sim.time);
        fprintf('Quota veicolo (Alt): %.2f m\n', robotModel.altitude);
        dist_xy_reale = norm(w_arm_goal_position(1:2) - robotModel.eta(1:2));
        fprintf('Distanza XY reale Veicolo -> Nodulo: %.3f m\n', dist_xy_reale);
    end
    
    if robotModel.altitude <= alt_threshold
        fprintf('\n[FSM] Atterraggio completato! Quota=%.3f m\n', robotModel.altitude);
        current_phase = 3;
        actionManager.setCurrentAction(3, sim.time, true);  % binario!
        fprintf('[FSM] t=%.1f -> Transizione a Fase 3 (Manipulation)\n', sim.time);
        logger.t_phase2 = sim.time;
    end  
 elseif current_phase == 3
    tool_pos = robotModel.wTt(1:3,4);
    tool_err = norm(tool_pos - w_arm_goal_position);

    if mod(sim.loopCounter, round(1/sim.dt)) == 0
        fprintf('\n--- Fase 3 (Manipulation) | t=%.1f ---\n', sim.time);
        fprintf('Tool -> Goal (Dist): %.3f m\n', tool_err);
        tool_err_vec = w_arm_goal_position - tool_pos;
        fprintf('  Err XYZ: [%.3f, %.3f, %.3f] m\n', tool_err_vec(1), tool_err_vec(2), tool_err_vec(3));
        fprintf('  q: [%.2f %.2f %.2f %.2f %.2f %.2f %.2f] rad\n', robotModel.q);
        fprintf('  q_dot_norm=%.4f | stable_counter=%d/%d\n', ...
        norm(robotModel.q_dot), stable_counter, stable_steps_required);
    end

    if tool_err < tool_threshold && norm(robotModel.q_dot) < 0.01
        stable_counter = stable_counter + 1;
    else
        stable_counter = 0;
    end

    if stable_counter >= stable_steps_required && ~missione_notificata
        fprintf('\n>>> MISSIONE RIUSCITA: sistema stabile per 2s <<<\n');
        fprintf('    tool_err=%.4f m | q_dot_norm=%.4f rad/s\n', ...
                tool_err, norm(robotModel.q_dot));
        missione_notificata = true;
    end
end
    
    % 2. Compute control commands for current action
    [v_nu, q_dot] = actionManager.computeICAT(robotModel, sim.time);

    % 3. Step the simulator (integrate velocities)
    sim.step(v_nu, q_dot);

    % 4. Send updated state to Unity
    unity.send(robotModel);

    % 5. Logging
    logger.update(sim.time, sim.loopCounter);

    % 6. Optional debug prints
    if mod(sim.loopCounter, round(1 / sim.dt)) == 0
        fprintf('t = %.2f s\n', sim.time);
        fprintf('alt = %.2f m\n', robotModel.altitude);
    end

    % 7. Optional real-time slowdown
    SlowdownToRealtime(dt);
end

% Display plots
logger.plotAll(logger.t_phase1, logger.t_phase2);
%logger.plotAltitudeSafety(logger.t_phase1, logger.t_phase2);
% Clean up Unity interface
delete(unity);