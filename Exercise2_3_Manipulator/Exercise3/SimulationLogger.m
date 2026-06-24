classdef SimulationLogger < handle
    properties
        t            % time vector
        ql           % joint positions (7 x maxLoops)
        qdotl        % joint velocities (7 x maxLoops)
        qr           % joint positions (7 x maxLoops)
        qdotr        % joint velocities (7 x maxLoops)
        xdotbar_task % reference velocities for tasks (cell array)
        robot        % robot model
        action_set   % set of actions
        n
        % --- Q2: cooperative-manipulation logging ---
        phase_log     % phase index at each loop (1,2,3)
        xdot_nc_l     % non-cooperative Cartesian vel, left  (6 x maxLoops)
        xdot_nc_r     % non-cooperative Cartesian vel, right (6 x maxLoops)
        xdot_coop_l   % cooperative Cartesian vel, left       (6 x maxLoops)
        xdot_coop_r   % cooperative Cartesian vel, right      (6 x maxLoops)
        xdotbar_obj   % desired object Cartesian velocity     (6 x maxLoops)
        tool_dist     % || wTt_L - wTt_R || translational distance (1 x maxLoops)
        tool_dist_vec % wTt_L(1:3,4) - wTt_R(1:3,4)            (3 x maxLoops)
        lastLoop      % highest loop index actually written
        task_activation_l % Left tasks activation status (nTasks x maxLoops)
        task_activation_r % Right tasks activation status (nTasks x maxLoops)
    end
    methods
        function obj = SimulationLogger(maxLoops, robotModel, action_set)
            obj.robot = robotModel;
            obj.action_set = action_set;
            obj.t = zeros(1, maxLoops);
            obj.ql = zeros(7, maxLoops);
            obj.qdotl = zeros(7, maxLoops);
            obj.qr = zeros(7, maxLoops);
            obj.qdotr = zeros(7, maxLoops);
            obj.n = length(action_set.actions);
            l = zeros(1,obj.n);
            for i=1:obj.n
                l(i) = length(action_set.actions{i});
            end
            obj.xdotbar_task = cell(length(action_set.actions), max(l), maxLoops);

            % --- Q2 preallocation ---
            obj.phase_log   = zeros(1, maxLoops);
            obj.xdot_nc_l   = zeros(6, maxLoops);
            obj.xdot_nc_r   = zeros(6, maxLoops);
            obj.xdot_coop_l = zeros(6, maxLoops);
            obj.xdot_coop_r = zeros(6, maxLoops);
            obj.xdotbar_obj = zeros(6, maxLoops);
            obj.tool_dist     = zeros(1, maxLoops);
            obj.tool_dist_vec = zeros(3, maxLoops);
            obj.lastLoop = 0;

            % Activation preallocation (Maximum tasks per action is bounded by max(l))
            obj.task_activation_l = zeros(max(l), maxLoops);
            obj.task_activation_r = zeros(max(l), maxLoops);
        end

        function update(obj, t, loop, current_action_idx_L, current_action_idx_R)
            % Fallback index logic if action indices are not supplied
            if nargin < 4, current_action_idx_L = 1; end
            if nargin < 5, current_action_idx_R = 1; end

            % Store robot state
            obj.t(loop) = t;
            obj.ql(:, loop) = obj.robot.left_arm.q;
            obj.qdotl(:, loop) = obj.robot.left_arm.qdot;
            obj.qr(:, loop) = obj.robot.right_arm.q;
            obj.qdotr(:, loop) = obj.robot.right_arm.qdot;
            obj.lastLoop = max(obj.lastLoop, loop);

            % Store task reference velocities and activation matrices
            for i=1:obj.n
                for j=1:length(obj.action_set.actions{i})
                    task_obj = obj.action_set.actions{i}{j};
                    obj.xdotbar_task{i,j,loop} = task_obj.xdotbar;

                    % Log actual execution status for the current running action
                    if i == current_action_idx_L && strcmp(task_obj.ID, 'L')
                        obj.task_activation_l(j, loop) = norm(diag(task_obj.A));
                    end
                    if i == current_action_idx_R && strcmp(task_obj.ID, 'R')
                        obj.task_activation_r(j, loop) = norm(diag(task_obj.A));
                    end
                end
            end

            % --- Q2: tool-tool distance ---
            pL = obj.robot.left_arm.wTt(1:3,4);
            pR = obj.robot.right_arm.wTt(1:3,4);
            obj.tool_dist_vec(:, loop) = pL - pR;
            obj.tool_dist(loop) = norm(pL - pR);
        end

        function logCoop(obj, loop, phase, xdot_nc_l, xdot_nc_r, ...
                          xdot_coop_l, xdot_coop_r, xdotbar_obj)
            obj.phase_log(loop)     = phase;
            obj.xdot_nc_l(:, loop)   = xdot_nc_l;
            obj.xdot_nc_r(:, loop)   = xdot_nc_r;
            obj.xdot_coop_l(:, loop) = xdot_coop_l;
            obj.xdot_coop_r(:, loop) = xdot_coop_r;
            obj.xdotbar_obj(:, loop) = xdotbar_obj;
        end

function plotAll(obj, action, task)
            % Clamp idx to the smallest array size actually available,
            % so any off-by-one mismatch between lastLoop and the
            % preallocated arrays can never cause an out-of-bounds error.
            maxIdx = min([obj.lastLoop, size(obj.ql,2), size(obj.qdotl,2), ...
                          size(obj.qr,2), size(obj.qdotr,2), ...
                          size(obj.task_activation_l,2), size(obj.task_activation_r,2)]);
            idx = 1:maxIdx;
            tt = obj.t(idx);

            % Forza tt ad essere un vettore riga per consistenza
            if iscolumn(tt), tt = tt'; end

            % Figure 1: Left Arm
            figure(1);
            subplot(2,1,1);
            plot(tt, obj.ql(:, idx), 'LineWidth', 2); grid on;
            title('Left Arm - Joint Positions'); ylabel('Position [rad]');
            legend('q1','q2','q3','q4','q5','q6','q7','Location','best');
            subplot(2,1,2);
            plot(tt, obj.qdotl(:, idx), 'LineWidth', 2); grid on;
            title('Left Arm - Joint Velocities'); xlabel('Time [s]'); ylabel('Velocity [rad/s]');
            legend('qd1','qd2','qd3','qd4','qd5','qd6','qd7','Location','best');

            % Figure 2: Right Arm
            figure(2);
            subplot(2,1,1);
            plot(tt, obj.qr(:, idx), 'LineWidth', 2); grid on;
            title('Right Arm - Joint Positions'); ylabel('Position [rad]');
            legend('q1','q2','q3','q4','q5','q6','q7','Location','best');
            subplot(2,1,2);
            plot(tt, obj.qdotr(:, idx), 'LineWidth', 2); grid on;
            title('Right Arm - Joint Velocities'); xlabel('Time [s]'); ylabel('Velocity [rad/s]');
            legend('qd1','qd2','qd3','qd4','qd5','qd6','qd7','Location','best');

            % Figure 3: Task References
            figure(3);
            s = squeeze(obj.xdotbar_task(action,:,:));
            nt = length(task);
            for i=1:nt
                subplot(1,nt,i)
                % Costruzione robusta: ogni cella può avere dimensione
                % diversa (6 per task Cartesiani, 7 per joint-space come
                % TaskJointLimits/TaskStop), quindi paddiamo invece di
                % usare cell2mat che si rompe con dimensioni miste.
                col_cells = s(task(i), idx);
                dims = cellfun(@numel, col_cells);
                maxdim = max(dims);
                data = nan(maxdim, length(idx));
                for c = 1:length(idx)
                    v = col_cells{c};
                    if ~isempty(v)
                        data(1:numel(v), c) = v(:);
                    end
                end

                plot(tt, data, 'LineWidth', 1.5)
                grid on; xlabel('Time [s]'); ylabel('Ref [rad/s - m/s]');
                if(obj.action_set.actions{action}{task(i)}.task_name=="T")
                    legend('wx','wy','wz','vx','vy','vz','Location','best');
                end
                title(sprintf('R:%s Tsk:%d %s', obj.action_set.actions{action}{task(i)}.ID, task(i), obj.action_set.actions{action}{task(i)}.task_name));
            end
            sgtitle(sprintf('Action Set %d References', action));
%%FIGURE 5
figure(5); clf;
hold on; grid on;

plot(tt, obj.task_activation_l(:, idx), 'LineWidth', 1.5);

title('Left Arm - Task Activations');
xlabel('Time [s]');
ylabel('Activation');
ylim([-0.1 1.1]);

legend(arrayfun(@(x) sprintf('Task %d', x), ...
    1:size(obj.task_activation_l,1), 'UniformOutput', false));
            % =================================================================
            % FIGURE 6: Operational & Cooperative Tasks Activations (OM & C)
            % =================================================================
figure(6); clf;
hold on; grid on;

plot(tt, obj.task_activation_r(:, idx), 'LineWidth', 1.5);

title('Right Arm - Task Activations');
xlabel('Time [s]');
ylabel('Activation');
ylim([-0.1 1.1]);

legend(arrayfun(@(x) sprintf('Task %d', x), ...
    1:size(obj.task_activation_r,1), 'UniformOutput', false));
end
    
    
    function plotCoopAnalysis(obj)
            maxIdx = min([obj.lastLoop, size(obj.xdot_nc_l,2), size(obj.xdot_nc_r,2), ...
                          size(obj.xdot_coop_l,2), size(obj.xdot_coop_r,2), ...
                          size(obj.xdotbar_obj,2), size(obj.tool_dist,2)]);
            idx = 1:maxIdx;
            tt        = obj.t(idx);
            phase_v   = obj.phase_log(idx);
            xncl      = obj.xdot_nc_l(:, idx);
            xncr      = obj.xdot_nc_r(:, idx);
            xcl       = obj.xdot_coop_l(:, idx);
            xcr       = obj.xdot_coop_r(:, idx);
            xobj      = obj.xdotbar_obj(:, idx);
            dist      = obj.tool_dist(idx);
            in2 = (phase_v == 2);

            if ~any(in2)
                warning('No Phase 2 samples logged; cooperative plots will be empty.');
            end
            labels = {'\omega_x','\omega_y','\omega_z','v_x','v_y','v_z'};

            %% Figure A — Desired vs Non-Cooperative Velocities
            figure('Name','Q2 - Desired vs Non-Coop','Color','w');
            for i = 1:6
                subplot(3,2,i);
                plot(tt(in2), xobj(i,in2), 'k-',  'LineWidth', 2); hold on;
                plot(tt(in2), xncl(i,in2), 'b--', 'LineWidth', 1.3);
                plot(tt(in2), xncr(i,in2), 'r-.', 'LineWidth', 1.3);
                grid on; ylabel(labels{i});
                if i == 1
                    legend('Des','NC L','NC R','Location','best');
                end
                if i >= 5, xlabel('Time [s]'); end
            end
            sgtitle('Desired Obj Vel vs Non-Coop EE Velocities');

            %% Figure B — Cooperative Velocities L vs R
            figure('Name','Q2 - Coop L vs R','Color','w');
            for i = 1:6
                subplot(3,2,i);
                plot(tt(in2), xcl(i,in2), 'b-',  'LineWidth', 1.6); hold on;
                plot(tt(in2), xcr(i,in2), 'r--', 'LineWidth', 1.6);
                grid on; ylabel(labels{i});
                if i == 1
                    legend('Coop L','Coop R','Location','best');
                end
                if i >= 5, xlabel('Time [s]'); end
            end
            sgtitle('Cooperative Cartesian EE Velocities (Phase 2)');

            %% Figure C — Coop vs Non-Coop Error Norm (Tracking Errors)
            figure('Name','Q2 - Velocity Errors','Color','w');
            diffL = sqrt(sum((xcl - xncl).^2, 1));
            diffR = sqrt(sum((xcr - xncr).^2, 1));
            plot(tt(in2), diffL(in2), 'b-', 'LineWidth', 1.6); hold on;
            plot(tt(in2), diffR(in2), 'r--', 'LineWidth', 1.6);
            grid on; xlabel('Time [s]'); ylabel('||\dot{x}_{coop} - \dot{x}_{nc}||');
            legend('Left Error','Right Error','Location','best');
            title('Coop vs Non-Coop Velocity Tracking Error');

            %% Figure D — Rigid Grasp Constraint Check
            figure('Name','Q2 - Grasp Constraint','Color','w');
            plot(tt, dist, 'k-', 'LineWidth', 2); hold on;
            phase_change = find(diff(phase_v) ~= 0);
            for k = phase_change
                xline(tt(k), '--', sprintf('P%d\\rightarrowP%d', phase_v(k), phase_v(k+1)));
            end
            grid on; xlabel('Time [s]'); ylabel('Distance [m]');
            title('EE Distance (Rigid Grasp Constraint)');
            if any(in2)
                ylim_pad = 0.1*max(dist(in2)) + 1e-4;
                ylim([min(dist(in2))-ylim_pad, max(dist(in2))+ylim_pad]);
            end
        end
    end
end