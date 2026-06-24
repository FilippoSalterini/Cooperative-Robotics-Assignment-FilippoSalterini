% classdef SimulationLogger < handle
%     properties
%         t            % time vector
%         ql           % joint positions left
%         qdotl        % joint velocities left
%         qr           % joint positions right
%         qdotr        % joint velocities right
%         xdotbar_task % reference velocities for tasks (cell array)
%         robot        % robot model
%         action_set   % set of actions
%         n
%         activation  
%         valid_steps  
%         tool_dist     % distanza tra i tool frame
%         obj_vel_des   % xdotbar cooperativo (media LT2/RT2)
%         obj_vel_L     % wJo_L * qdot_L
%         obj_vel_R     % wJo_R * qdot_R
%         rigid_resid   % norm(wJo_L*qdotL - wJo_R*qdotR)
%         phase_log     % fase per ogni step
%     end
% 
%     methods
%         function obj = SimulationLogger(maxLoops, robotModel, action_set)
%             obj.robot      = robotModel;
%             obj.action_set = action_set;
%             obj.t          = zeros(1, maxLoops);
%             obj.ql         = zeros(7, maxLoops);
%             obj.qdotl      = zeros(7, maxLoops);
%             obj.qr         = zeros(7, maxLoops);
%             obj.qdotr      = zeros(7, maxLoops);
%             obj.n          = length(action_set.actions);
%             obj.valid_steps = 0;
% 
%             l = zeros(1, obj.n);
%             for i = 1:obj.n
%                 l(i) = length(action_set.actions{i});
%             end
%             obj.xdotbar_task = cell(length(action_set.actions), max(l), maxLoops);
%             obj.activation   = struct();
%             obj.tool_dist   = zeros(1, maxLoops);
%             obj.obj_vel_des = zeros(6, maxLoops);
%             obj.obj_vel_L   = zeros(6, maxLoops);
%             obj.obj_vel_R   = zeros(6, maxLoops);
%             obj.rigid_resid = zeros(1, maxLoops);
%             obj.phase_log   = zeros(1, maxLoops);
%         end
% 
%         function update(obj, t, loop, phase, q_dot, left_tool_task2, right_tool_task2)
%             obj.valid_steps   = loop;
%             obj.t(loop)       = t;
%             obj.ql(:, loop)   = obj.robot.left_arm.q;
%             obj.qdotl(:, loop)= obj.robot.left_arm.qdot;
%             obj.qr(:, loop)   = obj.robot.right_arm.q;
%             obj.qdotr(:, loop)= obj.robot.right_arm.qdot;
%             obj.phase_log(loop) = phase;
%             obj.tool_dist(loop) = norm(obj.robot.left_arm.wTt(1:3,4) - obj.robot.right_arm.wTt(1:3,4));
%             if phase == 2
%                     qdot_l = q_dot(1:7);
%                     qdot_r = q_dot(8:14);
% 
%                     r_skew_l = obj.robot.left_arm.wTt(1:3,1:3) * skew(obj.robot.left_arm.tTo(1:3,4));
%                     w_tSo_l  = [eye(3), zeros(3); r_skew_l', eye(3)];
%                     wJo_l    = w_tSo_l * obj.robot.left_arm.wJt;
% 
%                     r_skew_r = obj.robot.right_arm.wTt(1:3,1:3) * skew(obj.robot.right_arm.tTo(1:3,4));
%                     w_tSo_r  = [eye(3), zeros(3); r_skew_r', eye(3)];
%                     wJo_r    = w_tSo_r * obj.robot.right_arm.wJt;
% 
%                     obj.obj_vel_L(:,loop) = wJo_l * qdot_l;
%                     obj.obj_vel_R(:,loop) = wJo_r * qdot_r;
%                     obj.rigid_resid(loop) = norm(wJo_l*qdot_l - wJo_r*qdot_r);
%                     obj.obj_vel_des(:,loop) = 0.5*(left_tool_task2.xdotbar + right_tool_task2.xdotbar);
%             end
% 
%             % Store xdotbar
%             for i = 1:obj.n
%                 for j = 1:length(obj.action_set.actions{i})
%                     obj.xdotbar_task{i,j,loop} = obj.action_set.actions{i}{j}.xdotbar;
%                 end
%             end
% 
%             % Store activations (mean of diag(A) per task, scalar per step)
%             for i = 1:obj.n
%                 for j = 1:length(obj.action_set.actions{i})
%                     tsk   = obj.action_set.actions{i}{j};
%                     fname = matlab.lang.makeValidName(tsk.task_name);
%                     if string(tsk.task_name) == "LJL" || string(tsk.task_name) == "RJL"
%                         val = max(diag(tsk.A)); % Prende il giunto più vicino alla rottura
%                     else
%                         val = mean(diag(tsk.A)); % Per gli altri task tieni pure la media
%                     end
%                     if ~isfield(obj.activation, fname)
%                         obj.activation.(fname) = zeros(1, length(obj.t));
%                     end
%                     obj.activation.(fname)(loop) = val;
%                 end
%             end
%         end
% 
% function plotAll(obj, action, task)
%             T = obj.t(1:obj.valid_steps);
%             t_end = T(end);
% 
%             % --- RILEVAMENTO AUTOMATICO DEI TEMPI DI TRANSIZIONE ---
%             phases = obj.phase_log(1:obj.valid_steps);
%             idx_phase2 = find(phases == 2, 1, 'first');
%             if ~isempty(idx_phase2), t_phase1 = T(idx_phase2); else, t_phase1 = t_end; end
%             idx_phase3 = find(phases == 3, 1, 'first');
%             if ~isempty(idx_phase3), t_phase2 = T(idx_phase3); else, t_phase2 = t_end; end
% 
%             phase_colors = [0.85 0.95 1.0; 0.85 1.0 0.85; 1.0 0.95 0.85];
% 
%             % ==========================================
%             % FIGURE 11: Left arm
%             % ==========================================
%             if ishandle(11), set(findobj(11, 'Type', 'axes'), 'DeleteFcn', ''); end
%             figure(11); clf;
% 
%             % Subplot 1: Posizioni
%             subplot(2,1,1); hold on; xlim([T(1), t_end]);
%             yl = [-2*pi, 2*pi];
%             h1 = fill([T(1) t_phase1 t_phase1 T(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
%             h2 = fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
%             h3 = fill([t_phase2 t_end t_end t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
%             set([h1 h2 h3], 'HandleVisibility', 'off');
%             xl1 = xline(t_phase1, '--k', 'LineWidth', 1.1); xl2 = xline(t_phase2, '--k', 'LineWidth', 1.1);
%             set([xl1 xl2], 'HandleVisibility', 'off');
%             plot(T, obj.ql(:,1:obj.valid_steps), 'LineWidth', 2);
%             title('Left arm — joint positions');
%             legend('q_1','q_2','q_3','q_4','q_5','q_6','q_7', 'Location', 'northeast'); % Spostata a Nord-Est
%             ylim([min(min(obj.ql(:,1:obj.valid_steps)))-0.2, max(max(obj.ql(:,1:obj.valid_steps)))+0.2]);
%             grid on; box on; hold off;
% 
%             % Subplot 2: Velocità
%             subplot(2,1,2); hold on; xlim([T(1), t_end]);
%             yl = [-10, 10];
%             h1 = fill([T(1) t_phase1 t_phase1 T(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
%             h2 = fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
%             h3 = fill([t_phase2 t_end t_end t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
%             set([h1 h2 h3], 'HandleVisibility', 'off');
%             xl1 = xline(t_phase1, '--k', 'LineWidth', 1.1); xl2 = xline(t_phase2, '--k', 'LineWidth', 1.1);
%             set([xl1 xl2], 'HandleVisibility', 'off');
%             plot(T, obj.qdotl(:,1:obj.valid_steps), 'LineWidth', 2);
%             title('Left arm — joint velocities');
%             legend('qd_1','qd_2','qd_3','qd_4','qd_5','qd_6','qd_7', 'Location', 'northeast'); % Spostata a Nord-Est
%             ylim([min(min(obj.qdotl(:,1:obj.valid_steps)))-0.2, max(max(obj.qdotl(:,1:obj.valid_steps)))+0.2]);
%             grid on; box on; hold off;
% 
%             % ==========================================
%             % FIGURE 12: Right arm
%             % ==========================================
%             if ishandle(12), set(findobj(12, 'Type', 'axes'), 'DeleteFcn', ''); end
%             figure(12); clf;
% 
%             % Subplot 1: Posizioni
%             subplot(2,1,1); hold on; xlim([T(1), t_end]);
%             yl = [-2*pi, 2*pi];
%             h1 = fill([T(1) t_phase1 t_phase1 T(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
%             h2 = fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
%             h3 = fill([t_phase2 t_end t_end t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
%             set([h1 h2 h3], 'HandleVisibility', 'off');
%             xl1 = xline(t_phase1, '--k', 'LineWidth', 1.1); xl2 = xline(t_phase2, '--k', 'LineWidth', 1.1);
%             set([xl1 xl2], 'HandleVisibility', 'off');
%             plot(T, obj.qr(:,1:obj.valid_steps), 'LineWidth', 2);
%             title('Right arm — joint positions');
%             legend('q_1','q_2','q_3','q_4','q_5','q_6','q_7', 'Location', 'northeast'); % Spostata a Nord-Est
%             ylim([min(min(obj.qr(:,1:obj.valid_steps)))-0.2, max(max(obj.qr(:,1:obj.valid_steps)))+0.2]);
%             grid on; box on; hold off;
% 
%             % Subplot 2: Velocità
%             subplot(2,1,2); hold on; xlim([T(1), t_end]);
%             yl = [-10, 10];
%             h1 = fill([T(1) t_phase1 t_phase1 T(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
%             h2 = fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
%             h3 = fill([t_phase2 t_end t_end t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
%             set([h1 h2 h3], 'HandleVisibility', 'off');
%             xl1 = xline(t_phase1, '--k', 'LineWidth', 1.1); xl2 = xline(t_phase2, '--k', 'LineWidth', 1.1);
%             set([xl1 xl2], 'HandleVisibility', 'off');
%             plot(T, obj.qdotr(:,1:obj.valid_steps), 'LineWidth', 2);
%             title('Right arm — joint velocities');
%             legend('qd_1','qd_2','qd_3','qd_4','qd_5','qd_6','qd_7', 'Location', 'northeast'); % Spostata a Nord-Est
%             ylim([min(min(obj.qdotr(:,1:obj.valid_steps)))-0.2, max(max(obj.qdotr(:,1:obj.valid_steps)))+0.2]);
%             grid on; box on; hold off;
% 
%             % ==========================================
%             % FIGURE 13: xdotbar selected tasks (Spostata da 3 a 13)
%             % ==========================================
%             if ishandle(13), set(findobj(13, 'Type', 'axes'), 'DeleteFcn', ''); end
%             figure(13); clf;
%             s  = squeeze(obj.xdotbar_task(action,:,:));
%             nt = length(task);
%             for i = 1:nt
%                 subplot(1, nt, i); hold on;
%                 data = cell2mat(s(task(i), :));
%                 data = data(:, 1:end-1);
%                 T3 = obj.t(1:size(data,2));
%                 xlim([T3(1), T3(end)]);
% 
%                 yl = [min(min(data))-0.5, max(max(data))+0.5];
%                 h1 = fill([T3(1) t_phase1 t_phase1 T3(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
%                 h2 = fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
%                 h3 = fill([t_phase2 T3(end) T3(end) t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
%                 set([h1 h2 h3], 'HandleVisibility', 'off');
%                 xl1 = xline(t_phase1, '--k', 'LineWidth', 1.1); xl2 = xline(t_phase2, '--k', 'LineWidth', 1.1);
%                 set([xl1 xl2], 'HandleVisibility', 'off');
% 
%                 plot(T3, data', '.-', 'LineWidth', 1.2);
%                 ylim(yl);
% 
%                 if obj.action_set.actions{action}{task(i)}.task_name == "T"
%                     legend('wx','wy','wz','vx','vy','vz', 'Location', 'best');
%                 end
%                 title(sprintf('Robot %s - Task %d (%s)', ...
%                     obj.action_set.actions{action}{task(i)}.ID, task(i), ...
%                     obj.action_set.actions{action}{task(i)}.task_name));
%                 grid on; box on; hold off;
%             end
% 
%             % ==========================================
%             % FIGURE 14: Task activations (Grid) (Spostata da 4 a 14)
%             % ==========================================
%             preferred_order = {'LJL','RJL','LA','RA','LT','RT','LT2','RT2','RG','STOP'};
%             task_names = fieldnames(obj.activation);
%             ordered = preferred_order(ismember(preferred_order, task_names));
%             extra = setdiff(task_names, ordered, 'stable');
%             ordered = [ordered, extra];
% 
%             num_tasks = length(ordered);
%             if num_tasks > 0
%                 cols = 5; rows = ceil(num_tasks / cols);
%                 if ishandle(14), set(findobj(14, 'Type', 'axes'), 'DeleteFcn', ''); end
%                 figure('Name','Task Activations','Color','w'); clf;
%                 for i = 1:num_tasks
%                     fname = ordered{i};
%                     data  = obj.activation.(fname)(1:obj.valid_steps);
%                     subplot(rows, cols, i); hold on;
%                     xlim([T(1), t_end]);
% 
%                     yl = [-0.5, 1.5];
%                     h1 = fill([T(1) t_phase1 t_phase1 T(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
%                     h2 = fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
%                     h3 = fill([t_phase2 t_end t_end t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
%                     set([h1 h2 h3], 'HandleVisibility', 'off');
%                     xl1 = xline(t_phase1, '--k', 'LineWidth', 1.1); xl2 = xline(t_phase2, '--k', 'LineWidth', 1.1);
%                     set([xl1 xl2], 'HandleVisibility', 'off');
% 
%                     plot(T, data, 'LineWidth', 2, 'Color', [0.8500 0.3250 0.0980]);
%                     title(fname, 'Interpreter','none','FontWeight','bold');
%                     xlabel('Time [s]'); ylabel('Activation');
%                     ylim([-0.1, 1.1]);
%                     grid on; box on; hold off;
%                 end
%                 sgtitle('Task Activations over Time');
%             end
%         end
% 
%         function plotQ4(obj)
%             n = min(obj.valid_steps, size(obj.obj_vel_des,2));
%             T = obj.t(1:n);
%             t_end = T(end);
% 
%             % --- RILEVAMENTO AUTOMATICO DEI TEMPI DI TRANSIZIONE ---
%             phases = obj.phase_log(1:n);
%             idx_phase2 = find(phases == 2, 1, 'first');
%             if ~isempty(idx_phase2), t_phase1 = T(idx_phase2); else, t_phase1 = t_end; end
%             idx_phase3 = find(phases == 3, 1, 'first');
%             if ~isempty(idx_phase3), t_phase2 = T(idx_phase3); else, t_phase2 = t_end; end
% 
%             phase_colors = [0.85 0.95 1.0; 0.85 1.0  0.85; 1.0  0.95 0.85];
% 
%             % --- FIGURE 15: Tool Frame Distance ---
%             if ishandle(15), set(findobj(15, 'Type', 'axes'), 'DeleteFcn', ''); end
%             figure('Name','Tool Frame Distance','Color','w'); hold on;
%             xlim([T(1), t_end]);
% 
%             yl = [min(obj.tool_dist(1:n))*0.9, max(obj.tool_dist(1:n))*1.1]; 
%             h1 = fill([T(1) t_phase1 t_phase1 T(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor','none','FaceAlpha',0.5);
%             h2 = fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor','none','FaceAlpha',0.5);
%             h3 = fill([t_phase2 t_end t_end t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor','none','FaceAlpha',0.5);
%             set([h1 h2 h3], 'HandleVisibility', 'off');
% 
%             % Semplificato in testo normale senza A corsiva problematica
%             xl1 = xline(t_phase1,'--k','A1 -> A2','LabelVerticalAlignment','bottom','LineWidth',1.2);
%             xl2 = xline(t_phase2,'--k','A2 -> A3','LabelVerticalAlignment','bottom','LineWidth',1.2);
%             set([xl1 xl2],'HandleVisibility','off');
% 
%             plot(T, obj.tool_dist(1:n), 'LineWidth', 2, 'Color', [0 0.4470 0.7410]);
%             xlabel('Time [s]'); ylabel('Distance [m]');
%             title('Distance between Left and Right Tool Frames');
%             ylim(yl); grid on; box on; hold off;
% 
%             % --- FIGURE 16: Object Linear Velocity Comparison ---
%             if ishandle(16), set(findobj(16, 'Type', 'axes'), 'DeleteFcn', ''); end
%             figure('Name','Object Linear Velocity Comparison','Color','w');
%             labels_lin = {'v_x','v_y','v_z'};
%             for i = 1:3
%                 subplot(3,1,i); hold on; xlim([T(1), t_end]);
%                 all_vals = [obj.obj_vel_des(3+i,1:n), obj.obj_vel_L(3+i,1:n), obj.obj_vel_R(3+i,1:n)];
%                 margin_v = max(0.01, (max(all_vals) - min(all_vals)) * 0.1); 
%                 yl = [min(all_vals) - margin_v, max(all_vals) + margin_v];
% 
%                 h1 = fill([T(1) t_phase1 t_phase1 T(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor','none','FaceAlpha',0.5);
%                 h2 = fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor','none','FaceAlpha',0.5);
%                 h3 = fill([t_phase2 t_end t_end t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor','none','FaceAlpha',0.5);
%                 set([h1 h2 h3], 'HandleVisibility', 'off');
% 
%                 xl1 = xline(t_phase1,'--k','LineWidth',1.1); xl2 = xline(t_phase2,'--k','LineWidth',1.1);
%                 set([xl1 xl2],'HandleVisibility','off');
% 
%                 plot(T, obj.obj_vel_des(3+i,1:n), 'k--', 'LineWidth', 1.5);
%                 plot(T, obj.obj_vel_L(3+i,1:n), 'LineWidth', 1.2);
%                 plot(T, obj.obj_vel_R(3+i,1:n), 'LineWidth', 1.2);
%                 ylabel(labels_lin{i}); ylim(yl);
% 
%                 if i==1
%                     legend('Desired','From Left arm','From Right arm', 'Location', 'northeast');
%                     title('Object Linear Velocity: Desired vs Estimated by Each Arm');
%                 end
%                 grid on; box on; hold off;
%             end
%             xlabel('Time [s]');
% 
%             % --- FIGURE 17: Object Angular Velocity Comparison ---
%             if ishandle(17), set(findobj(17, 'Type', 'axes'), 'DeleteFcn', ''); end
%             figure('Name','Object Angular Velocity Comparison','Color','w');
% 
%             % 1. Label pulite senza codice LaTeX problematico
%             labels_ang = {'\omega_x [rad/s]','\omega_y [rad/s]','\omega_z [rad/s]'};
% 
%             for i = 1:3
%                 subplot(3,1,i); hold on; xlim([T(1), t_end]);
%                 all_vals = [obj.obj_vel_des(i,1:n), obj.obj_vel_L(i,1:n), obj.obj_vel_R(i,1:n)];
%                 margin_v = max(0.01, (max(all_vals) - min(all_vals)) * 0.1); 
%                 yl = [min(all_vals) - margin_v, max(all_vals) + margin_v];
% 
%                 h1 = fill([T(1) t_phase1 t_phase1 T(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor','none','FaceAlpha',0.5);
%                 h2 = fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor','none','FaceAlpha',0.5);
%                 h3 = fill([t_phase2 t_end t_end t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor','none','FaceAlpha',0.5);
%                 set([h1 h2 h3], 'HandleVisibility', 'off');
% 
%                 xl1 = xline(t_phase1,'--k','LineWidth',1.1); xl2 = xline(t_phase2,'--k','LineWidth',1.1);
%                 set([xl1 xl2],'HandleVisibility','off');
% 
%                 plot(T, obj.obj_vel_des(i,1:n), 'k--', 'LineWidth', 1.5);
%                 plot(T, obj.obj_vel_L(i,1:n), 'LineWidth', 1.2);
%                 plot(T, obj.obj_vel_R(i,1:n), 'LineWidth', 1.2);
% 
%                 % 2. Ylabel passata normalmente senza interprete LaTeX
%                 ylabel(labels_ang{i}); 
%                 ylim(yl);
% 
%                 if i==1
%                     legend('Desired','From Left arm','From Right arm', 'Location', 'northeast');
%                     title('Object Angular Velocity: Desired vs Estimated by Each Arm');
%                 end
%                 grid on; box on; hold off;
%             end
%             xlabel('Time [s]');
%             % --- FIGURE 18: Rigid Constraint Residual ---
%             if ishandle(18), set(findobj(18, 'Type', 'axes'), 'DeleteFcn', ''); end
%             figure('Name','Rigid Constraint Residual','Color','w'); hold on;
%             xlim([T(1), t_end]);
% 
%             res_vals = obj.rigid_resid(1:n);
%             margin_r = max(0.005, (max(res_vals) - min(res_vals)) * 0.1);
%             yl = [min(res_vals) - margin_r, max(res_vals) + margin_r];
% 
%             h1 = fill([T(1) t_phase1 t_phase1 T(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor','none','FaceAlpha',0.5);
%             h2 = fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor','none','FaceAlpha',0.5);
%             h3 = fill([t_phase2 t_end t_end t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor','none','FaceAlpha',0.5);
%             set([h1 h2 h3], 'HandleVisibility', 'off');
% 
%             % Semplificato in testo normale
%             xl1 = xline(t_phase1,'--k','A1 -> A2','LabelVerticalAlignment','bottom','LineWidth',1.2);
%             xl2 = xline(t_phase2,'--k','A2 -> A3','LabelVerticalAlignment','bottom','LineWidth',1.2);
%             set([xl1 xl2],'HandleVisibility','off');
% 
%             plot(T, res_vals, 'LineWidth', 1.8, 'Color', [0.8500 0.3250 0.0980]);
%             xlabel('Time [s]'); 
% 
%             % Label pulita, corta e priva di bug! La formula completa è già nel titolo.
%             ylabel('Rigid Residual [rad/s]'); 
% 
%             title('Rigid Grasp Constraint Residual: $\|J_{o,L} \dot{q}_L - J_{o,R} \dot{q}_R\|$', 'Interpreter', 'latex');
%             ylim(yl); grid on; box on; hold off;
% end
%     end
% end

classdef SimulationLogger < handle
    properties
        t            % time vector
        ql           % joint positions left
        qdotl        % joint velocities left
        qr           % joint positions right
        qdotr        % joint velocities right
        xdotbar_task % reference velocities for tasks (cell array)
        robot        % robot model
        action_set   % set of actions
        n
        activation  
        valid_steps  
        tool_dist     % distanza tra i tool frame
        obj_vel_des   % xdotbar cooperativo (media LT2/RT2)
        obj_vel_L     % wJo_L * qdot_L
        obj_vel_R     % wJo_R * qdot_R
        rigid_resid   % norm(wJo_L*qdotL - wJo_R*qdotR)
        phase_log     % fase per ogni step
    end
    methods
        function obj = SimulationLogger(maxLoops, robotModel, action_set)
            obj.robot      = robotModel;
            obj.action_set = action_set;
            obj.t          = zeros(1, maxLoops);
            obj.ql         = zeros(7, maxLoops);
            obj.qdotl      = zeros(7, maxLoops);
            obj.qr         = zeros(7, maxLoops);
            obj.qdotr      = zeros(7, maxLoops);
            obj.n          = length(action_set.actions);
            obj.valid_steps = 0;
            l = zeros(1, obj.n);
            for i = 1:obj.n
                l(i) = length(action_set.actions{i});
            end
            obj.xdotbar_task = cell(length(action_set.actions), max(l), maxLoops);
            obj.activation   = struct();
            obj.tool_dist   = zeros(1, maxLoops);
            obj.obj_vel_des = zeros(6, maxLoops);
            obj.obj_vel_L   = zeros(6, maxLoops);
            obj.obj_vel_R   = zeros(6, maxLoops);
            obj.rigid_resid = zeros(1, maxLoops);
            obj.phase_log   = zeros(1, maxLoops);
        end

        function update(obj, t, loop, phase, q_dot, left_tool_task2, right_tool_task2)
            obj.valid_steps   = loop;
            obj.t(loop)       = t;
            obj.ql(:, loop)   = obj.robot.left_arm.q;
            obj.qdotl(:, loop)= obj.robot.left_arm.qdot;
            obj.qr(:, loop)   = obj.robot.right_arm.q;
            obj.qdotr(:, loop)= obj.robot.right_arm.qdot;
            obj.phase_log(loop) = phase;
            obj.tool_dist(loop) = norm(obj.robot.left_arm.wTt(1:3,4) - obj.robot.right_arm.wTt(1:3,4));

            if phase == 2
                    qdot_l = q_dot(1:7);
                    qdot_r = q_dot(8:14);

                    r_skew_l = obj.robot.left_arm.wTt(1:3,1:3) * skew(obj.robot.left_arm.tTo(1:3,4));
                    w_tSo_l  = [eye(3), zeros(3); r_skew_l', eye(3)];
                    wJo_l    = w_tSo_l * obj.robot.left_arm.wJt;

                    r_skew_r = obj.robot.right_arm.wTt(1:3,1:3) * skew(obj.robot.right_arm.tTo(1:3,4));
                    w_tSo_r  = [eye(3), zeros(3); r_skew_r', eye(3)];
                    wJo_r    = w_tSo_r * obj.robot.right_arm.wJt;

                    obj.obj_vel_L(:,loop) = wJo_l * qdot_l;
                    obj.obj_vel_R(:,loop) = wJo_r * qdot_r;
                    obj.rigid_resid(loop) = norm(wJo_l*qdot_l - wJo_r*qdot_r);
                    obj.obj_vel_des(:,loop) = 0.5*(left_tool_task2.xdotbar + right_tool_task2.xdotbar);
            end

            % Store xdotbar
            for i = 1:obj.n
                for j = 1:length(obj.action_set.actions{i})
                    obj.xdotbar_task{i,j,loop} = obj.action_set.actions{i}{j}.xdotbar;
                end
            end

            % Store activations (mean of diag(A) per task, scalar per step)
            for i = 1:obj.n
                for j = 1:length(obj.action_set.actions{i})
                    tsk   = obj.action_set.actions{i}{j};
                    fname = matlab.lang.makeValidName(tsk.task_name);
                    if string(tsk.task_name) == "LJL" || string(tsk.task_name) == "RJL"
                        val = max(diag(tsk.A)); % Prende il giunto più vicino alla rottura
                    else
                        val = mean(diag(tsk.A)); % Per gli altri task tieni pure la media
                    end                    
                    if ~isfield(obj.activation, fname)
                        obj.activation.(fname) = zeros(1, length(obj.t));
                    end
                    obj.activation.(fname)(loop) = val;
                end
            end
        end

        function plotAll(obj, ~, ~)
            T = obj.t(1:obj.valid_steps);
            t_end = T(end);

            % --- RILEVAMENTO AUTOMATICO DEI TEMPI DI TRANSIZIONE ---
            phases = obj.phase_log(1:obj.valid_steps);
            idx_phase2 = find(phases == 2, 1, 'first');
            if ~isempty(idx_phase2), t_phase1 = T(idx_phase2); else, t_phase1 = t_end; end
            idx_phase3 = find(phases == 3, 1, 'first');
            if ~isempty(idx_phase3), t_phase2 = T(idx_phase3); else, t_phase2 = t_end; end
            phase_colors = [0.85 0.95 1.0; 0.85 1.0 0.85; 1.0 0.95 0.85];

            % ==========================================
            % FIGURE 11: Left arm — positions & velocities
            % ==========================================
            if ishandle(11), set(findobj(11, 'Type', 'axes'), 'DeleteFcn', ''); end
            figure(11); clf;

            % Subplot 1: Posizioni
            subplot(2,1,1); hold on; xlim([T(1), t_end]);
            yl = [min(min(obj.ql(:,1:obj.valid_steps)))-0.2, max(max(obj.ql(:,1:obj.valid_steps)))+0.2];
            fill([T(1) t_phase1 t_phase1 T(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
            fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
            fill([t_phase2 t_end t_end t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
            xline(t_phase1, '--k', 'LineWidth', 1.1); xline(t_phase2, '--k', 'LineWidth', 1.1);
            plot(T, obj.ql(:,1:obj.valid_steps), 'LineWidth', 2);
            title('Left arm — joint positions'); ylabel('Position [rad]');
            legend('q_1','q_2','q_3','q_4','q_5','q_6','q_7', 'Location', 'northeast');
            ylim(yl); grid on; box on; hold off;

            % Subplot 2: Velocità
            subplot(2,1,2); hold on; xlim([T(1), t_end]);
            yl = [min(min(obj.qdotl(:,1:obj.valid_steps)))-0.2, max(max(obj.qdotl(:,1:obj.valid_steps)))+0.2];
            fill([T(1) t_phase1 t_phase1 T(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
            fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
            fill([t_phase2 t_end t_end t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
            xline(t_phase1, '--k', 'LineWidth', 1.1); xline(t_phase2, '--k', 'LineWidth', 1.1);
            plot(T, obj.qdotl(:,1:obj.valid_steps), 'LineWidth', 2);
            title('Left arm — joint velocities'); xlabel('Time [s]'); ylabel('Velocity [rad/s]');
            legend('qd_1','qd_2','qd_3','qd_4','qd_5','qd_6','qd_7', 'Location', 'northeast');
            ylim(yl); grid on; box on; hold off;

            % ==========================================
            % FIGURE 12: Right arm — positions & velocities
            % ==========================================
            if ishandle(12), set(findobj(12, 'Type', 'axes'), 'DeleteFcn', ''); end
            figure(12); clf;

            % Subplot 1: Posizioni
            subplot(2,1,1); hold on; xlim([T(1), t_end]);
            yl = [min(min(obj.qr(:,1:obj.valid_steps)))-0.2, max(max(obj.qr(:,1:obj.valid_steps)))+0.2];
            fill([T(1) t_phase1 t_phase1 T(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
            fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
            fill([t_phase2 t_end t_end t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
            xline(t_phase1, '--k', 'LineWidth', 1.1); xline(t_phase2, '--k', 'LineWidth', 1.1);
            plot(T, obj.qr(:,1:obj.valid_steps), 'LineWidth', 2);
            title('Right arm — joint positions'); ylabel('Position [rad]');
            legend('q_1','q_2','q_3','q_4','q_5','q_6','q_7', 'Location', 'northeast');
            ylim(yl); grid on; box on; hold off;

            % Subplot 2: Velocità
            subplot(2,1,2); hold on; xlim([T(1), t_end]);
            yl = [min(min(obj.qdotr(:,1:obj.valid_steps)))-0.2, max(max(obj.qdotr(:,1:obj.valid_steps)))+0.2];
            fill([T(1) t_phase1 t_phase1 T(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
            fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
            fill([t_phase2 t_end t_end t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
            xline(t_phase1, '--k', 'LineWidth', 1.1); xline(t_phase2, '--k', 'LineWidth', 1.1);
            plot(T, obj.qdotr(:,1:obj.valid_steps), 'LineWidth', 2);
            title('Right arm — joint velocities'); xlabel('Time [s]'); ylabel('Velocity [rad/s]');
            legend('qd_1','qd_2','qd_3','qd_4','qd_5','qd_6','qd_7', 'Location', 'northeast');
            ylim(yl); grid on; box on; hold off;

            % ==========================================
            % FIGURE 14: Safety Task Activations (Grid 2x2)
            % ==========================================
            safety_tasks = {'LJL','RJL','LA','RA'};
            task_names = fieldnames(obj.activation);
            ordered = safety_tasks(ismember(safety_tasks, task_names));

            num_tasks = length(ordered);
            if num_tasks > 0
                cols = 2; rows = 2;
                if ishandle(14), set(findobj(14, 'Type', 'axes'), 'DeleteFcn', ''); end
                figure('Name','Safety Task Activations','Color','w'); clf;

                for i = 1:num_tasks
                    fname = ordered{i};
                    data  = obj.activation.(fname)(1:obj.valid_steps);
                    subplot(rows, cols, i); hold on;
                    xlim([T(1), t_end]);

                    yl = [-0.1, 1.1];
                    fill([T(1) t_phase1 t_phase1 T(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
                    fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
                    fill([t_phase2 t_end t_end t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
                    xline(t_phase1, '--k', 'LineWidth', 1.1); xline(t_phase2, '--k', 'LineWidth', 1.1);

                    plot(T, data, 'LineWidth', 2, 'Color', [0.8500 0.3250 0.0980]);
                    title(sprintf('Safety Task: %s', fname), 'Interpreter','none','FontWeight','bold');
                    xlabel('Time [s]'); ylabel('Activation');
                    ylim(yl); grid on; box on; hold off;
                end
                sgtitle('Safety Task Activations over Time (Stress Test Scenario)');
            end
        end

        function plotQ4(obj)
            n = min(obj.valid_steps, size(obj.obj_vel_des,2));
            T = obj.t(1:n);
            t_end = T(end);

            % --- RILEVAMENTO AUTOMATICO DEI TEMPI DI TRANSIZIONE ---
            phases = obj.phase_log(1:n);
            idx_phase2 = find(phases == 2, 1, 'first');
            if ~isempty(idx_phase2), t_phase1 = T(idx_phase2); else, t_phase1 = t_end; end
            idx_phase3 = find(phases == 3, 1, 'first');
            if ~isempty(idx_phase3), t_phase2 = T(idx_phase3); else, t_phase2 = t_end; end

            phase_colors = [0.85 0.95 1.0; 0.85 1.0  0.85; 1.0  0.95 0.85];

            % --- FIGURE 15: Tool Frame Distance ---
            if ishandle(15), set(findobj(15, 'Type', 'axes'), 'DeleteFcn', ''); end
            figure('Name','Tool Frame Distance','Color','w'); hold on;
            xlim([T(1), t_end]);

            yl = [min(obj.tool_dist(1:n))*0.9, max(obj.tool_dist(1:n))*1.1]; 
            h1 = fill([T(1) t_phase1 t_phase1 T(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor','none','FaceAlpha',0.5);
            h2 = fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor','none','FaceAlpha',0.5);
            h3 = fill([t_phase2 t_end t_end t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor','none','FaceAlpha',0.5);
            set([h1 h2 h3], 'HandleVisibility', 'off');

            % Semplificato in testo normale senza A corsiva problematica
            xl1 = xline(t_phase1,'--k','A1 -> A2','LabelVerticalAlignment','bottom','LineWidth',1.2);
            xl2 = xline(t_phase2,'--k','A2 -> A3','LabelVerticalAlignment','bottom','LineWidth',1.2);
            set([xl1 xl2],'HandleVisibility','off');

            plot(T, obj.tool_dist(1:n), 'LineWidth', 2, 'Color', [0 0.4470 0.7410]);
            xlabel('Time [s]'); ylabel('Distance [m]');
            title('Distance between Left and Right Tool Frames');
            ylim(yl); grid on; box on; hold off;

            % --- FIGURE 16: Object Linear Velocity Comparison ---
            if ishandle(16), set(findobj(16, 'Type', 'axes'), 'DeleteFcn', ''); end
            figure('Name','Object Linear Velocity Comparison','Color','w');
            labels_lin = {'v_x','v_y','v_z'};
            for i = 1:3
                subplot(3,1,i); hold on; xlim([T(1), t_end]);
                all_vals = [obj.obj_vel_des(3+i,1:n), obj.obj_vel_L(3+i,1:n), obj.obj_vel_R(3+i,1:n)];
                margin_v = max(0.01, (max(all_vals) - min(all_vals)) * 0.1); 
                yl = [min(all_vals) - margin_v, max(all_vals) + margin_v];

                h1 = fill([T(1) t_phase1 t_phase1 T(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor','none','FaceAlpha',0.5);
                h2 = fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor','none','FaceAlpha',0.5);
                h3 = fill([t_phase2 t_end t_end t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor','none','FaceAlpha',0.5);
                set([h1 h2 h3], 'HandleVisibility', 'off');

                xl1 = xline(t_phase1,'--k','LineWidth',1.1); xl2 = xline(t_phase2,'--k','LineWidth',1.1);
                set([xl1 xl2],'HandleVisibility','off');

                plot(T, obj.obj_vel_des(3+i,1:n), 'k--', 'LineWidth', 1.5);
                plot(T, obj.obj_vel_L(3+i,1:n), 'LineWidth', 1.2);
                plot(T, obj.obj_vel_R(3+i,1:n), 'LineWidth', 1.2);
                ylabel(labels_lin{i}); ylim(yl);

                if i==1
                    legend('Desired','From Left arm','From Right arm', 'Location', 'northeast');
                    title('Object Linear Velocity: Desired vs Estimated by Each Arm');
                end
                grid on; box on; hold off;
            end
            xlabel('Time [s]');

            % --- FIGURE 17: Object Angular Velocity Comparison ---
            if ishandle(17), set(findobj(17, 'Type', 'axes'), 'DeleteFcn', ''); end
            figure('Name','Object Angular Velocity Comparison','Color','w');

            % 1. Label pulite senza codice LaTeX problematico
            labels_ang = {'\omega_x [rad/s]','\omega_y [rad/s]','\omega_z [rad/s]'};

            for i = 1:3
                subplot(3,1,i); hold on; xlim([T(1), t_end]);
                all_vals = [obj.obj_vel_des(i,1:n), obj.obj_vel_L(i,1:n), obj.obj_vel_R(i,1:n)];
                margin_v = max(0.01, (max(all_vals) - min(all_vals)) * 0.1); 
                yl = [min(all_vals) - margin_v, max(all_vals) + margin_v];

                h1 = fill([T(1) t_phase1 t_phase1 T(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor','none','FaceAlpha',0.5);
                h2 = fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor','none','FaceAlpha',0.5);
                h3 = fill([t_phase2 t_end t_end t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor','none','FaceAlpha',0.5);
                set([h1 h2 h3], 'HandleVisibility', 'off');

                xl1 = xline(t_phase1,'--k','LineWidth',1.1); xl2 = xline(t_phase2,'--k','LineWidth',1.1);
                set([xl1 xl2],'HandleVisibility','off');

                plot(T, obj.obj_vel_des(i,1:n), 'k--', 'LineWidth', 1.5);
                plot(T, obj.obj_vel_L(i,1:n), 'LineWidth', 1.2);
                plot(T, obj.obj_vel_R(i,1:n), 'LineWidth', 1.2);

                % 2. Ylabel passata normalmente senza interprete LaTeX
                ylabel(labels_ang{i}); 
                ylim(yl);

                if i==1
                    legend('Desired','From Left arm','From Right arm', 'Location', 'northeast');
                    title('Object Angular Velocity: Desired vs Estimated by Each Arm');
                end
                grid on; box on; hold off;
            end
            xlabel('Time [s]');

                    % --- FIGURE 18: Rigid Constraint Residual ---
            if ishandle(18), set(findobj(18, 'Type', 'axes'), 'DeleteFcn', ''); end
            figure('Name','Rigid Constraint Residual','Color','w'); hold on;
            xlim([T(1), t_end]);

            res_vals = obj.rigid_resid(1:n);
            margin_r = max(0.005, (max(res_vals) - min(res_vals)) * 0.1);
            yl = [min(res_vals) - margin_r, max(res_vals) + margin_r];

            h1 = fill([T(1) t_phase1 t_phase1 T(1)], [yl(1) yl(1) yl(2) yl(2)], phase_colors(1,:), 'EdgeColor','none','FaceAlpha',0.5);
            h2 = fill([t_phase1 t_phase2 t_phase2 t_phase1], [yl(1) yl(1) yl(2) yl(2)], phase_colors(2,:), 'EdgeColor','none','FaceAlpha',0.5);
            h3 = fill([t_phase2 t_end t_end t_phase2], [yl(1) yl(1) yl(2) yl(2)], phase_colors(3,:), 'EdgeColor','none','FaceAlpha',0.5);
            set([h1 h2 h3], 'HandleVisibility', 'off');

            % Semplificato in testo normale
            xl1 = xline(t_phase1,'--k','A1 -> A2','LabelVerticalAlignment','bottom','LineWidth',1.2);
            xl2 = xline(t_phase2,'--k','A2 -> A3','LabelVerticalAlignment','bottom','LineWidth',1.2);
            set([xl1 xl2],'HandleVisibility','off');

            plot(T, res_vals, 'LineWidth', 1.8, 'Color', [0.8500 0.3250 0.0980]);
            xlabel('Time [s]'); 

            % Label pulita, corta e priva di bug! La formula completa è già nel titolo.
            ylabel('Rigid Residual [rad/s]'); 

            title('Rigid Grasp Constraint Residual: $\|J_{o,L} \dot{q}_L - J_{o,R} \dot{q}_R\|$', 'Interpreter', 'latex');
            ylim(yl); grid on; box on; hold off;
        end
    end
end