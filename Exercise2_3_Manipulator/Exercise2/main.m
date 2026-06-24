%%STUDENT FILIPPO SALTERINI 4516129
function main()
%Add path
addpath('./simulation_scripts');
addpath('./tools')
addpath('./icat')
addpath('./tasks')
clc;clear;close all; 
%Simulation Parameters
dt = 0.005;
end_time = 20;

% Initialize Franka Emika Panda Model
model = load("panda.mat");

%Simulation Setup
real_robot = false;

%Initiliaze panda_arm() Class, specifying the base offset w.r.t World Frame
arm1=panda_arm(model,eye(4),"L");
wTb2 = [-1 0 0 1.06;
         0 -1 0 -0.01; 
         0 0 1 0; 
         0 0 0 1];
arm2=panda_arm(model,wTb2,"R");

%Initialize Bimanual Simulator Class
bm_sim=bimanual_sim(dt,arm1,arm2,end_time);

%Define Object Shape and origin Frame
obj_length = 0.10;
w_obj_pos = [0.5 0 0.59]';
w_obj_ori = rotation(0,0,0);
half_obj_len = obj_length/2;
p_gl = w_obj_pos - [0; half_obj_len; 0]; % grasp left
p_gr = w_obj_pos + [0; half_obj_len; 0]; % grasp right

% Goal orientation: arm1 rotates +30deg around y, arm2 -30deg (mirrored base)
arm1.setGoal(w_obj_pos, w_obj_ori, p_gl, rotation(pi, -pi/6, 0));
arm2.setGoal(w_obj_pos, w_obj_ori, p_gr, rotation(0,  pi+pi/6, 0));

%Define Object goal frame (Cooperative Motion)
% wTog=[rotation(0,0,0) [0.65, -0.35, 0.28]'; 0 0 0 1];
% wTog = [rotation(0,0,0) [0.65, -0.35, 0.20]'; 0 0 0 1]; % stress test
wTog = [rotation(pi/2, 0, 0) [2.0, -1.0, 0.20]'; 0 0 0 1]; % stress test
arm1.set_obj_goal(wTog);
arm2.set_obj_goal(wTog);

% Initialize object pose
arm1.wTo = [w_obj_ori, w_obj_pos; 0 0 0 1];
arm2.wTo = [w_obj_ori, w_obj_pos; 0 0 0 1];

% Initialize dist_to_goal ( and rot goal)  to avoid false early transition
arm1.dist_to_goal = [1;1;1];
arm2.dist_to_goal = [1;1;1];
arm1.rot_to_goal = [1;1;1];
arm2.rot_to_goal = [1;1;1];

%Define Tasks
left_tool_task   = tool_task("L","LT");
right_tool_task  = tool_task("R","RT");
left_tool_task2  = tool_task("L","LT2");
right_tool_task2 = tool_task("R","RT2");
left_tool_task_alt  = TaskAltitude_EE("L", "LA");
right_tool_task_alt = TaskAltitude_EE("R", "RA");
left_tool_task_jl   = TaskJointLimits("L", "LJL");
right_tool_task_jl  = TaskJointLimits("R", "RJL");
rigid_task = TaskRigidGrasp("RG");
stop_task = TaskStop("STOP");

% Phase 1: reach grasping points
go_to = {left_tool_task_jl, right_tool_task_jl, ...
         left_tool_task_alt, right_tool_task_alt, ...
         left_tool_task, right_tool_task};

% Phase 2
coop_motion = {rigid_task, left_tool_task_jl, right_tool_task_jl, ...
               left_tool_task_alt, right_tool_task_alt, ...
               left_tool_task2, right_tool_task2, ...
               };

% Phase 3
stop_phase = {left_tool_task_alt, right_tool_task_alt, stop_task};

%Load Action Manager
actionManager = ActionManager();
actionManager.addAction(go_to);
actionManager.addAction(coop_motion);
actionManager.addAction(stop_phase);

%Initiliaze robot interface
robot_udp=UDP_interface(real_robot);

%Initialize logger
logger=SimulationLogger(ceil(end_time/dt)+1,bm_sim,actionManager);

% State variables
phase = 1;
tol = 0.01;
last_log_time = -5; % force first print at t=0

fprintf('=== SIMULATION START ===\n');
%var per stabilita tra fase 2->3
phase2_stable_steps = 0;
phase2_stable_required = round(1.0 / dt);

%Main simulation Loop
for t = 0:dt:end_time

    % 1. Receive UDP
    [ql,qr]=robot_udp.udp_receive(t);
    if real_robot==true
        bm_sim.left_arm.q=ql;
        bm_sim.right_arm.q=qr;
    end

    % 2. Update kinematics
    bm_sim.update_full_kinematics();
    if t == 0
        fprintf('wTt left pos:  [%.4f %.4f %.4f]\n', bm_sim.left_arm.wTt(1:3,4));
        fprintf('wTt right pos: [%.4f %.4f %.4f]\n', bm_sim.right_arm.wTt(1:3,4));
        fprintf('wTg left pos:  [%.4f %.4f %.4f]\n', arm1.wTg(1:3,4));
        fprintf('wTg right pos: [%.4f %.4f %.4f]\n', arm2.wTg(1:3,4));
    end
    % 3. Transizione Phase 1 -> 2
    if phase == 1
        err_l = norm(bm_sim.left_arm.dist_to_goal);
        err_r = norm(bm_sim.right_arm.dist_to_goal);
        err_rot_l = norm(bm_sim.left_arm.rot_to_goal);
        err_rot_r = norm(bm_sim.right_arm.rot_to_goal);

       if err_l < tol && err_r < tol && err_rot_l < tol && err_rot_r < tol            
            fprintf('wTt left  ori:\n'); disp(bm_sim.left_arm.wTt(1:3,1:3));
            fprintf('wTt right ori:\n'); disp(bm_sim.right_arm.wTt(1:3,1:3));
            fprintf('wTg left  ori:\n'); disp(arm1.wTg(1:3,1:3));
            fprintf('wTg right ori:\n'); disp(arm2.wTg(1:3,1:3));
            bm_sim.left_arm.set_rigid_attachment();
            bm_sim.right_arm.set_rigid_attachment();
            rigid_task.activate();
            actionManager.setCurrentAction(2, t);
            phase = 2;
            fprintf('>>> PHASE 2 START at t=%.3f\n', t);
            fprintf('    tTo left:  [%.4f %.4f %.4f]\n', bm_sim.left_arm.tTo(1:3,4));
            fprintf('    tTo right: [%.4f %.4f %.4f]\n', bm_sim.right_arm.tTo(1:3,4));
        end
    end
    % 4. Compute TPIK
    [q_dot] = actionManager.computeICAT(bm_sim, t);

    % 5. Coordination policy (Phase 2 only)
    if phase == 2
        [v_ang_l, v_lin_l] = CartError(bm_sim.left_arm.wTog, bm_sim.left_arm.wTo);
        [v_ang_r, v_lin_r] = CartError(bm_sim.right_arm.wTog, bm_sim.right_arm.wTo);
        v_lin = 0.5*(v_lin_l + v_lin_r);
        v_ang = 0.5*(v_ang_l + v_ang_r);
           if norm(v_lin) < tol && norm(v_ang) < tol
    phase2_stable_steps = phase2_stable_steps + 1;
else
    phase2_stable_steps = 0;
end
        if phase2_stable_steps >= phase2_stable_required
            actionManager.setCurrentAction(3, t);
            phase = 3;
            fprintf('>>> PHASE 3 START at t=%.3f\n', t);
        end
    end
    % 6. Integrate
    bm_sim.sim(q_dot);

    % 7. Send, log
    robot_udp.send(t,bm_sim);
    logger.update(bm_sim.time, bm_sim.loopCounter, phase, q_dot, left_tool_task2, right_tool_task2);

    % 8. Print log
    if t - last_log_time >= 1.0 - dt/2
        err_l = norm(bm_sim.left_arm.dist_to_goal);
        err_r = norm(bm_sim.right_arm.dist_to_goal);
        fprintf('t=%5.1fs | phase=%d | err_l=%.4f | err_r=%.4f | rot_l=%.4f | rot_r=%.4f', ...
            t, phase, err_l, err_r, ...
            norm(bm_sim.left_arm.rot_to_goal), norm(bm_sim.right_arm.rot_to_goal));
        if phase == 2
              fprintf(' | alt_l=%.4f | alt_r=%.4f | qL_minDist=%.4f | qR_minDist=%.4f', ...
              bm_sim.left_arm.wTt(3,4), bm_sim.right_arm.wTt(3,4), ...
              min(min(bm_sim.left_arm.q - bm_sim.left_arm.jlmin), min(bm_sim.left_arm.jlmax - bm_sim.left_arm.q)), ...
              min(min(bm_sim.right_arm.q - bm_sim.right_arm.jlmin), min(bm_sim.right_arm.jlmax - bm_sim.right_arm.q)));
        end

    fprintf('\n');
    last_log_time = t;

    end

    % 9. Slowdown
    SlowdownToRealtime(dt);
end

fprintf('=== SIMULATION END ===\n');

action=1;
tasks=[1];
logger.plotAll(action,tasks);
logger.plotQ4();

end