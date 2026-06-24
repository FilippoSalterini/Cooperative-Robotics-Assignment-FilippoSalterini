%% STUDENT: FILIPPO SALTERINI 4516129
function main()
%Add path
addpath('./simulation_scripts');
addpath('./tools')
addpath('./icat')
addpath('./tasks')
clc;clear;close all; 
%Simulation Parameters
dt = 0.005;
end_time = 25;

% Initialize Franka Emika Panda Model
model = load("panda.mat");

%Simulation Setup
real_robot = false;

%Initiliaze panda_arm() Class, specifying the base offset w.r.t World Frame
arm1=panda_arm(model,eye(4));
%TO DO: TRANSFORMATION MATRIX FROM WORLD FRAME TO RIGHT ARM BASE FRAME
wTb2 = [-1 0 0 1.06;
         0 -1 0 -0.01; 
         0 0 1 0; 
         0 0 0 1];
arm2=panda_arm(model,wTb2);

%Initialize Bimanual Simulator Class
bm_sim=bimanual_sim(dt,arm1,arm2,end_time);

%Define Object Shape and origin Frame
obj_length = 0.06;
w_obj_pos  = [0.5; 0; 0.59];
w_obj_ori  = rotation(0, 0, 0);
half_obj_len   = obj_length / 2;

%% NORMALE
% p_gl = w_obj_pos - [half_obj_len; 0; 0]; %il grasp point di snistra
% p_gr = w_obj_pos + [half_obj_len; 0; 0]; %il grasp point di destra

%% STRESS 
p_gl = w_obj_pos - [half_obj_len*2.5; 0; 0];  % più lontano dal centro
p_gr = w_obj_pos + [half_obj_len; 0; 0]; % normale


%Set goal frames for left and right arm, based on object frame
%TO DO: Set arm goal frame based on object frame.
arm1.setGoal(w_obj_pos, w_obj_ori, p_gl, rotation(pi, -deg2rad(20), 0));
arm2.setGoal(w_obj_pos, w_obj_ori, p_gr, rotation(0, pi+deg2rad(20), 0));

%Define Object goal frame (Cooperative Motion)
%% TEST NORMALE
% wTog = [rotation(0,0,0), [0.60; 0.40; 0.48]; 0 0 0 1];

%% STRESS TEST
wTog = [rotation(0,0,0), [0.15; 0.15; 0.15]; 0 0 0 1];

arm1.set_obj_goal(wTog);
arm2.set_obj_goal(wTog);

% %Define Tasks, input values(Robot type(L,R,BM), Task Name)
% left_tool_task=tool_task("L","LT");
% right_tool_task=tool_task("R","RT");
arm1.wTo = [w_obj_ori, w_obj_pos; 0 0 0 1];
arm2.wTo = [w_obj_ori, w_obj_pos; 0 0 0 1];
arm1.dist_to_goal = [1;1;1];
arm2.dist_to_goal = [1;1;1];
arm1.rot_to_goal  = [1;1;1];
arm2.rot_to_goal  = [1;1;1];
% Tasks
left_jl    = TaskJointLimits('L', 'LJL');
right_jl   = TaskJointLimits('R', 'RJL');
left_alt   = TaskAltitude_EE('L', 'LA');
right_alt  = TaskAltitude_EE('R', 'RA');
left_tool  = tool_task('L', 'LT');
right_tool = tool_task('R', 'RT');

left_coop  = TaskCoopVelocity('L', 'LC');
right_coop = TaskCoopVelocity('R', 'RC');

left_stop  = TaskStop('L', 'LS');
right_stop = TaskStop('R', 'RS');

%Actions for each phase: go to phase, coop_motion phase, end_motion phase

%FASE1
go_to_L = {left_alt, left_jl, left_tool};
go_to_R = {right_alt, right_jl, right_tool};

%FASE2
coop_L  = {left_alt,left_jl,left_coop};
coop_R  = {right_alt,right_jl,right_coop};

%FASE3
stop_L = {left_alt, left_stop};
stop_R = {right_alt, right_stop};

%Load Action Manager Class and load actions
amL = ActionManager();
amL.addAction(go_to_L);
amL.addAction(coop_L);
amL.addAction(stop_L);

amR = ActionManager();
amR.addAction(go_to_R);
amR.addAction(coop_R);
amR.addAction(stop_R);

% qua separo AMs per TPIK1 non-cooperative step nella Phase 2
left_obj_motion  = TaskObjectMotion('L', 'LOM');
right_obj_motion = TaskObjectMotion('R', 'ROM');

nc_L = ActionManager();
nc_L.addAction({left_alt, left_jl, left_obj_motion});

nc_R = ActionManager();
nc_R.addAction({right_alt, right_jl, right_obj_motion});

%Initiliaze robot interface
robot_udp=UDP_interface(real_robot);

%Initialize logger
logger=SimulationLogger(ceil(end_time/dt)+1,bm_sim,amL);

%%GESTIONE VAR FASI 
phase = 1;
tol = 0.01;
phase2_stable = 0;
phase2_stable_req = round(1.0 / dt);
last_log_time = -5;

xdot_nc_l  = zeros(6,1);
xdot_nc_r  = zeros(6,1);
xdot_coop_l = zeros(6,1);
xdot_coop_r = zeros(6,1);
diff_L = 0;
diff_R = 0;

fprintf('=== SIMULATION START ===\n');

for t = 0:dt:end_time

    % 1. UDP
    [ql,qr] = robot_udp.udp_receive(t);
    if real_robot == true
        bm_sim.left_arm.q = ql;
        bm_sim.right_arm.q = qr;
    end

    % 2. Kinematics
    bm_sim.update_full_kinematics();

    % Log iniziale: verifica wTt e wTo al primo step
    if t == 0
        fprintf('[t=0] wTt_L pos: [%.4f %.4f %.4f]\n', arm1.wTt(1:3,4));
        fprintf('[t=0] wTt_R pos: [%.4f %.4f %.4f]\n', arm2.wTt(1:3,4));
        fprintf('[t=0] wTg_L pos: [%.4f %.4f %.4f]\n', arm1.wTg(1:3,4));
        fprintf('[t=0] wTg_R pos: [%.4f %.4f %.4f]\n', arm2.wTg(1:3,4));
        fprintf('[t=0] wTo   pos: [%.4f %.4f %.4f]\n', arm1.wTo(1:3,4));
    end

    %% 3. Phase 1 → 2
    if phase == 1
        if norm(arm1.dist_to_goal) < tol && norm(arm2.dist_to_goal) < tol && ...
           norm(arm1.rot_to_goal)  < tol && norm(arm2.rot_to_goal)  < tol

            arm1.set_rigid_attachment();
            arm2.set_rigid_attachment();
            fprintf('[GRASP] tTo_L: [%.4f %.4f %.4f]\n', arm1.tTo(1:3,4));
            fprintf('[GRASP] tTo_R: [%.4f %.4f %.4f]\n', arm2.tTo(1:3,4));
            amL.setCurrentAction(2, t);
            amR.setCurrentAction(2, t);
            phase = 2;
            fprintf('>>> PHASE 2 START at t=%.3f\n', t);
        end
    end

    %% 4. Compute joint velocities
    coop_log_xdot_nc_l   = zeros(6,1);
    coop_log_xdot_nc_r   = zeros(6,1);
    coop_log_xdot_coop_l = zeros(6,1);
    coop_log_xdot_coop_r = zeros(6,1);
    coop_log_xdotbar_obj = zeros(6,1);
 if abs(t - 5.0) < dt/2
    fprintf('\n--- DEBUG t=%.3f ---\n', t);
    fprintf('xdotbar      (desired obj) : [%.6f %.6f %.6f | %.6f %.6f %.6f]\n', xdotbar);
    fprintf('xdot_nc_l    (TPIK1 left)  : [%.6f %.6f %.6f | %.6f %.6f %.6f]\n', xdot_nc_l);
    fprintf('xdot_nc_r    (TPIK1 right) : [%.6f %.6f %.6f | %.6f %.6f %.6f]\n', xdot_nc_r);
    fprintf('xdot_coop_l  (TPIK2 left)  : [%.6f %.6f %.6f | %.6f %.6f %.6f]\n', xdot_coop_l);
    fprintf('xdot_coop_r  (TPIK2 right) : [%.6f %.6f %.6f | %.6f %.6f %.6f]\n', xdot_coop_r);
    fprintf('--- END DEBUG ---\n\n');
end

    if phase == 1

        qdot_l = amL.computeICAT(bm_sim, t);
        qdot_r = amR.computeICAT(bm_sim, t);
        q_dot  = [qdot_l; qdot_r];

    elseif phase == 2

        %% TPIK 1 — non-cooperative
        qdot_l_nc = nc_L.computeICAT(bm_sim, t);
        qdot_r_nc = nc_R.computeICAT(bm_sim, t);

        arm1.computeWJo();
        arm2.computeWJo();
        xdot_nc_l = arm1.wJo * qdot_l_nc;   % X_o left
        xdot_nc_r = arm2.wJo * qdot_r_nc;   % X_o right

        %% Coordination policy (appunti Step 3-7)
        % Step 3 motion space projectors
        Ho_l = arm1.wJo * pinv(arm1.wJo);   % H_a  6x6
        Ho_r = arm2.wJo * pinv(arm2.wJo);   % H_b  6x6
        H_ab = blkdiag(Ho_l, Ho_r);          % H_ab 12x12

        % Step 5velocita desiderata oggetto (da CartError)
        [v_ang, v_lin] = CartError(arm1.wTog, arm1.wTo);
        xdotbar = [Saturate(v_ang, 0.3); Saturate(v_lin, 0.3)];

        mu_0 = 0;
        mu_l = mu_0 + norm(xdotbar - xdot_nc_l);
        mu_r = mu_0 + norm(xdotbar - xdot_nc_r);

        % Media pesata (Step 5)
        xdot_avg = (mu_l * xdot_nc_l + mu_r * xdot_nc_r) / (mu_l + mu_r);
        Xdot_t = [xdot_avg; xdot_avg];   % 12x1

        % Step 6-7 proiezione sul sottospazio feasible
        C      = [Ho_l, -Ho_r];           % 6x12
        Xo_12  = H_ab * (eye(12) - pinv(C) * C) * Xdot_t;

        xdot_coop_l = Xo_12(1:6);
        xdot_coop_r = Xo_12(7:12);

        diff_L = norm(xdot_coop_l - xdot_nc_l);
        diff_R = norm(xdot_coop_r - xdot_nc_r);

        %% TPIK 2 — cooperative
        left_coop.setCoopVelocity(xdot_coop_l);
        right_coop.setCoopVelocity(xdot_coop_r);

        qdot_l = amL.computeICAT(bm_sim, t);
        qdot_r = amR.computeICAT(bm_sim, t);
        q_dot  = [qdot_l; qdot_r];

        coop_log_xdot_nc_l   = xdot_nc_l;
        coop_log_xdot_nc_r   = xdot_nc_r;
        coop_log_xdot_coop_l = xdot_coop_l;
        coop_log_xdot_coop_r = xdot_coop_r;
        coop_log_xdotbar_obj = xdotbar;

        % Update dist_to_goal
        arm1.dist_to_goal = v_lin;
        arm2.dist_to_goal = v_lin;

        % Phase 2 → 3 transition
        if norm(v_lin) < tol && norm(v_ang) < tol
            phase2_stable = phase2_stable + 1;
        else
            phase2_stable = 0;
        end
        if phase2_stable >= phase2_stable_req
            amL.setCurrentAction(3, t);
            amR.setCurrentAction(3, t);
            phase = 3;
            fprintf('>>> PHASE 3 START at t=%.3f\n', t);
        end

    else % phase == 3
        qdot_l = amL.computeICAT(bm_sim, t);
        qdot_r = amR.computeICAT(bm_sim, t);
        q_dot  = [qdot_l; qdot_r];
    end

    % 5. Integrate
    bm_sim.sim(q_dot);

    % 6. Send and log
    robot_udp.send(t, bm_sim);
    logger.update(bm_sim.time, bm_sim.loopCounter);
    logger.logCoop(bm_sim.loopCounter, phase, coop_log_xdot_nc_l, coop_log_xdot_nc_r, ...
                    coop_log_xdot_coop_l, coop_log_xdot_coop_r, coop_log_xdotbar_obj);

    % 7. Console log ogni secondo
    if t - last_log_time >= 1.0 - dt/2
        fprintf('t=%5.1fs | phase=%d | err_l=%.4f | err_r=%.4f | rot_l=%.4f | rot_r=%.4f\n', ...
            t, phase, norm(arm1.dist_to_goal), norm(arm2.dist_to_goal), ...
            norm(arm1.rot_to_goal), norm(arm2.rot_to_goal));

        if phase == 2
            fprintf('q_L: [%.2f %.2f %.2f %.2f %.2f %.2f %.2f]\n', arm1.q);
            fprintf('jlmin: [%.2f %.2f %.2f %.2f %.2f %.2f %.2f]\n', arm1.jlmin');
            fprintf('jlmax: [%.2f %.2f %.2f %.2f %.2f %.2f %.2f]\n', arm1.jlmax');

            fprintf('xdot_nc_L: [%.3f %.3f %.3f | %.3f %.3f %.3f]\n', xdot_nc_l);
            fprintf('xdot_nc_R: [%.3f %.3f %.3f | %.3f %.3f %.3f]\n', xdot_nc_r);
            fprintf('xdot_coop_L: [%.3f %.3f %.3f | %.3f %.3f %.3f]\n', xdot_coop_l);
            fprintf('xdot_coop_R: [%.3f %.3f %.3f | %.3f %.3f %.3f]\n', xdot_coop_r);
            fprintf('WTo pos:   [%.4f %.4f %.4f]\n', arm1.wTo(1:3,4));
            fprintf('wTog pos:  [%.4f %.4f %.4f]\n', arm1.wTog(1:3,4));
            fprintf(' stable_steps: %d / %d\n', phase2_stable, phase2_stable_req);                
            fprintf('diff_coop_vs_nc: L=%.4f  R=%.4f\n', diff_L, diff_R);

        end

        last_log_time = t;
    end

    SlowdownToRealtime(dt);
end

fprintf('=== SIMULATION END ===\n');
%Display joint position and velocity, Display for a given action, a number
%of tasks
action=1;
tasks=[1];
logger.plotAll(action,tasks);

% Q2: cooperative-manipulation analysis plots
logger.plotCoopAnalysis();
end