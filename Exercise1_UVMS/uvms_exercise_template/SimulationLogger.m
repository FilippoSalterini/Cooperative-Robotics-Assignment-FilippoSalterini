classdef SimulationLogger < handle
    properties
        t            % time vector
        q            % joint positions
        q_dot        % joint velocities
        eta          % vehicle pose
        v_nu         % vehicle velocity
        a            % task activations (diagonal only)
        xdotbar_task % reference velocities for tasks (cell array)
        robot        % robot model
        task_set     % set of tasks
        task_names   
        t_phase1
        t_phase2  
        altitude_log
    end

    methods
        function obj = SimulationLogger(maxLoops, robotModel, task_set)
            obj.robot = robotModel;
            obj.task_set = task_set;

            obj.t = zeros(1, maxLoops);
            obj.q = zeros(7, maxLoops);
            obj.q_dot = zeros(7, maxLoops);
            obj.eta = zeros(6, maxLoops);
            obj.v_nu = zeros(6, maxLoops);
            obj.altitude_log = zeros(1, maxLoops);

            % Store the diagonal of each activation matrix
            maxDiagSize = max(cellfun(@(t) size(t.A,1), task_set));
            obj.a = zeros(maxDiagSize, maxLoops, length(task_set));

            % Initialize cell array to store task reference velocities
            obj.xdotbar_task = cell(length(task_set), maxLoops);

            obj.task_names = cell(1, length(task_set));
            for i = 1:length(task_set)
                obj.task_names{i} = class(task_set{i});
            end
        end

        function update(obj, t, loop)
            % Store robot state
            obj.t(loop) = t;
            obj.q(:, loop) = obj.robot.q;
            obj.q_dot(:, loop) = obj.robot.q_dot;
            obj.eta(:, loop) = obj.robot.eta;
            obj.v_nu(:, loop) = obj.robot.v_nu;
            obj.altitude_log(loop) = obj.robot.altitude;
            % Store task activations (diagonal only) and reference velocities
            for i = 1:length(obj.task_set)
                diagA = diag(obj.task_set{i}.A);           % extract diagonal
                obj.a(1:length(diagA), loop, i) = diagA;
                obj.xdotbar_task{i, loop} = obj.task_set{i}.xdotbar;
            end
        end
        function plotAll(obj, t_phase1, t_phase2)

    phase_colors = [0.85 0.95 1.0;
                    0.85 1.0  0.85;
                    1.0  0.95 0.85];

    nTasks = size(obj.a, 3);

    for i = 1:nTasks
        figure(i + 2);
        clf;
        ax = axes();
        hold on;

        t_end = obj.t(end);

        % Bande colorate — escluse dalla legenda
        h1 = fill([obj.t(1) t_phase1 t_phase1 obj.t(1)], [-0.15 -0.15 1.15 1.15], ...
            phase_colors(1,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
        h2 = fill([t_phase1 t_phase2 t_phase2 t_phase1], [-0.15 -0.15 1.15 1.15], ...
            phase_colors(2,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
        h3 = fill([t_phase2 t_end t_end t_phase2], [-0.15 -0.15 1.15 1.15], ...
            phase_colors(3,:), 'EdgeColor', 'none', 'FaceAlpha', 0.5);
        set([h1 h2 h3], 'HandleVisibility', 'off');

        % Linee di transizione — escluse dalla legenda
        xl1 = xline(t_phase1, '--k', 'A1 \rightarrow A2', ...
            'LabelVerticalAlignment', 'bottom', 'LineWidth', 1.2);
        xl2 = xline(t_phase2, '--k', 'A2 \rightarrow A3', ...
            'LabelVerticalAlignment', 'bottom', 'LineWidth', 1.2);
        set([xl1 xl2], 'HandleVisibility', 'off');

        % Dati attivazione
        diagSize = size(obj.task_set{i}.A, 1);
        data = zeros(length(obj.t), diagSize);
        for d = 1:diagSize
            data(:,d) = squeeze(obj.a(d, :, i))';
        end

        colors = lines(diagSize);
        for d = 1:diagSize
            if diagSize == 1
                plot(obj.t, data(:,d), 'b', 'LineWidth', 1.8, ...
                    'DisplayName', 'A');
            else
                plot(obj.t, data(:,d), 'Color', colors(d,:), ...
                    'LineWidth', 1.5, 'DisplayName', sprintf('q_%d', d));
            end
        end

        xlabel('t [s]');
        ylabel('Activation A [-]');
        ylim([-0.1, 1.15]);
        xlim([obj.t(1), t_end]);

        taskLabel = obj.task_names{i};
        title(sprintf('Task %d: %s', i, taskLabel), ...
            'Interpreter', 'none', 'FontSize', 11);

        if diagSize > 1
            legend('Location', 'best');
        end

        grid on; box on;
        hold off;
    end

    % Traiettoria 3D
    figure(nTasks + 3);
    clf;
    hold on;

    [~, idx1] = min(abs(obj.t - t_phase1));
    [~, idx2] = min(abs(obj.t - t_phase2));

    % Fase 1
    plot3(obj.eta(1,1:idx1), obj.eta(2,1:idx1), obj.eta(3,1:idx1), ...
        'b-', 'LineWidth', 2, 'DisplayName', 'Phase 1 (Navigation)');
    % Fase 2
    plot3(obj.eta(1,idx1:idx2), obj.eta(2,idx1:idx2), obj.eta(3,idx1:idx2), ...
        'g-', 'LineWidth', 2, 'DisplayName', 'Phase 2 (Landing)');
    % Fase 3
    plot3(obj.eta(1,idx2:end), obj.eta(2,idx2:end), obj.eta(3,idx2:end), ...
        'r-', 'LineWidth', 2, 'DisplayName', 'Phase 3 (Manipulation)');

    % Marker punti chiave
    plot3(obj.eta(1,1), obj.eta(2,1), obj.eta(3,1), 'go', ...
        'MarkerSize', 10, 'MarkerFaceColor', 'g', 'DisplayName', 'Start');
    plot3(obj.eta(1,idx1), obj.eta(2,idx1), obj.eta(3,idx1), 'bs', ...
        'MarkerSize', 10, 'MarkerFaceColor', 'b', 'DisplayName', 'A1\rightarrowA2');
    plot3(obj.eta(1,idx2), obj.eta(2,idx2), obj.eta(3,idx2), 'r^', ...
        'MarkerSize', 10, 'MarkerFaceColor', 'r', 'DisplayName', 'A2\rightarrowA3');
    plot3(obj.eta(1,end), obj.eta(2,end), obj.eta(3,end), 'kx', ...
        'MarkerSize', 12, 'LineWidth', 2, 'DisplayName', 'End');

    xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
    title('Vehicle Trajectory (3D)');
    legend('Location', 'best');
    grid on; box on;
    view(45, 30);
    hold off;
        end

        function plotAltitudeSafety(obj, t_phase1, t_phase2)
    phase_colors = [0.85 0.95 1.0;
                    0.85 1.0  0.85;
                    1.0  0.95 0.85];
    t_end = obj.t(end);
    idx_alt = find(strcmp(obj.task_names, 'TaskAltitude'));

    % % --- Plot 1: Altitudine ---
    % figure();
    % clf; hold on;
    % h1 = fill([obj.t(1) t_phase1 t_phase1 obj.t(1)], [-1 -1 40 40], phase_colors(1,:), 'EdgeColor','none','FaceAlpha',0.5);
    % h2 = fill([t_phase1 t_phase2 t_phase2 t_phase1], [-1 -1 40 40], phase_colors(2,:), 'EdgeColor','none','FaceAlpha',0.5);
    % h3 = fill([t_phase2 t_end t_end t_phase2], [-1 -1 40 40], phase_colors(3,:), 'EdgeColor','none','FaceAlpha',0.5);
    % set([h1 h2 h3], 'HandleVisibility','off');
    % xl1 = xline(t_phase1,'--k','A1 \rightarrow A2','LabelVerticalAlignment','bottom','LineWidth',1.2);
    % xl2 = xline(t_phase2,'--k','A2 \rightarrow A3','LabelVerticalAlignment','bottom','LineWidth',1.2);
    % set([xl1 xl2],'HandleVisibility','off');
    % plot(obj.t, obj.altitude_log, 'b-', 'LineWidth', 2, 'DisplayName', 'Altitude');
    % hl1 = yline(1.5, '--', 'LineWidth', 1.2, 'Color', [0.8 0.4 0], 'DisplayName', 'alt\_max = 1.5 m');
    % hl2 = yline(0.5, '--', 'LineWidth', 1.2, 'Color', [0.8 0 0], 'DisplayName', 'alt\_min = 0.5 m');
    % xlabel('t [s]'); ylabel('Altitude [m]');
    % title('Vehicle Altitude');
    % legend('Location','best');
    % ylim([-0.5, max(obj.altitude_log)*1.1]);
    % xlim([obj.t(1), t_end]);
    % grid on; box on; hold off;

    % --- Plot 1: Altitudine ---
    figure();
    clf; hold on;
    xlim([obj.t(1), t_end]);
    fill([obj.t(1) t_phase1 t_phase1 obj.t(1)], [-1 -1 40 40], phase_colors(1,:), 'EdgeColor','none','FaceAlpha',0.5, 'HandleVisibility','off');
    fill([t_phase1 t_phase2 t_phase2 t_phase1], [-1 -1 40 40], phase_colors(2,:), 'EdgeColor','none','FaceAlpha',0.5, 'HandleVisibility','off');
    fill([t_phase2 t_end t_end t_phase2], [-1 -1 40 40], phase_colors(3,:), 'EdgeColor','none','FaceAlpha',0.5, 'HandleVisibility','off');
    xl1 = xline(t_phase1,'--k','A1 \rightarrow A2','LabelVerticalAlignment','bottom','LineWidth',1.2,'HandleVisibility','off');
    xl2 = xline(t_phase2,'--k','A2 \rightarrow A3','LabelVerticalAlignment','bottom','LineWidth',1.2,'HandleVisibility','off');
    plot(obj.t, obj.altitude_log, 'b-', 'LineWidth', 2, 'DisplayName', 'Altitude');
    yline(1.5, '--', 'LineWidth', 1.2, 'Color', [0.8 0.4 0], 'DisplayName', 'alt\_max = 1.5 m');
    yline(0.5, '--', 'LineWidth', 1.2, 'Color', [0.8 0 0], 'DisplayName', 'alt\_min = 0.5 m');
    xlabel('t [s]'); ylabel('Altitude [m]');
    title('Vehicle Altitude');
    legend('Location','best');
    ylim([-0.5, max(obj.altitude_log)*1.1]);
    grid on; box on; hold off;

    % --- Plot 2: Attivazione TaskAltitude ---
    figure();
    clf; hold on;
    h1 = fill([obj.t(1) t_phase1 t_phase1 obj.t(1)], [-0.15 -0.15 1.15 1.15], phase_colors(1,:), 'EdgeColor','none','FaceAlpha',0.5);
    h2 = fill([t_phase1 t_phase2 t_phase2 t_phase1], [-0.15 -0.15 1.15 1.15], phase_colors(2,:), 'EdgeColor','none','FaceAlpha',0.5);
    h3 = fill([t_phase2 t_end t_end t_phase2], [-0.15 -0.15 1.15 1.15], phase_colors(3,:), 'EdgeColor','none','FaceAlpha',0.5);
    set([h1 h2 h3], 'HandleVisibility','off');
    xl1 = xline(t_phase1,'--k','A1 \rightarrow A2','LabelVerticalAlignment','bottom','LineWidth',1.2);
    xl2 = xline(t_phase2,'--k','A2 \rightarrow A3','LabelVerticalAlignment','bottom','LineWidth',1.2);
    set([xl1 xl2],'HandleVisibility','off');
    data_alt = squeeze(obj.a(1, :, idx_alt));
    plot(obj.t, data_alt, 'r-', 'LineWidth', 2, 'DisplayName', 'TaskAltitude A');
    xlabel('t [s]'); ylabel('Activation A [-]');
    title('TaskAltitude — Activation');
    ylim([-0.1, 1.15]);
    xlim([obj.t(1), t_end]);
    legend('Location','best');
    grid on; box on; hold off;
        end 
    end
end