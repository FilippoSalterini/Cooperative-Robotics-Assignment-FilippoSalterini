classdef ActionManager < handle
    properties
        actions = {} % cell array of actions (each action = stack of tasks)
        currentAction = 1 % index of currently active action
        previousAction = []
        inTransition = false % flag transizione attiva
        transitionStart = 0 % tempo di simulazione inizio transizione
        transitionDuration = 2.0 % durata blending [s]
    end

    methods
        function obj = ActionManager(duration)
            if nargin > 0
                obj.transitionDuration = duration;
            end
        end

        function addAction(obj, taskStack)
            % Append actions in a structure
            obj.actions{end+1} = taskStack;
        end

        function setCurrentAction(obj, actionIndex, currentTime)
            % Switch to a different action
            if actionIndex >= 1 && actionIndex <= length(obj.actions)
                if actionIndex ~= obj.currentAction
                    obj.previousAction = obj.currentAction;
                    obj.currentAction = actionIndex;
                    obj.transitionStart = currentTime;
                    obj.inTransition = true;
                end
            else
                error('Action index out of range');
            end
        end

        function [ydotbar] = computeICAT(obj, bm_system, t)

            elapsed = 0;
            if obj.inTransition
                elapsed = t - obj.transitionStart;
                if elapsed >= obj.transitionDuration
                    obj.inTransition = false;
                    obj.previousAction = [];
                    elapsed = 0;
                end
            end

            currentTasks = obj.actions{obj.currentAction};

            if ~obj.inTransition
                % nessuna transizione   eesegui solo i task correnti
                tasksToExecute = currentTasks;
                for i = 1:length(tasksToExecute)
                    tasksToExecute{i}.updateReference(bm_system);
                    tasksToExecute{i}.updateJacobian(bm_system);
                    tasksToExecute{i}.updateActivation(bm_system);
                end
            else
                oldTasks = obj.actions{obj.previousAction};

                tasksToExecute = currentTasks;

                % aggiungi i task uscenti non presenti nella nuova azione
                for j = 1:length(oldTasks)
                    isShared = false;
                    for k = 1:length(currentTasks)
                        if oldTasks{j} == currentTasks{k}
                            isShared = true;
                            break;
                        end
                    end
                    if ~isShared
                        tasksToExecute{end+1} = oldTasks{j};
                    end
                end

                %% 1. Update references, Jacobians, activations + blending
                for i = 1:length(tasksToExecute)
                    task = tasksToExecute{i};
                    task.updateReference(bm_system);
                    task.updateJacobian(bm_system);
                    task.updateActivation(bm_system);

                    inCurrent = false;
                    inOld     = false;
                    for k = 1:length(currentTasks)
                        if task == currentTasks{k}
                            inCurrent = true; break;
                        end
                    end
                    for k = 1:length(oldTasks)
                        if task == oldTasks{k}
                            inOld = true; break;
                        end
                    end

                    if ~task.constrained
                        if inCurrent && ~inOld
                            % task nuoventra gradualmente
                            task.A = task.A * IncreasingBellShapedFunction(0, obj.transitionDuration, 0, 1, elapsed);
                        elseif ~inCurrent && inOld
                            % task vecch esce gradualmente
                            task.A = task.A * DecreasingBellShapedFunction(0, obj.transitionDuration, 0, 1, elapsed);
                        end
                        % task condiviso tra le due azioni: A invariata
                    else
                        %% TRANSITION FROM PREVIOUS ACTION SET TO NEXT ACTION SET
                        % task constrained (TaskRigidGrasp): switch binario
                        if ~inCurrent
                            task.A = task.A * 0;
                        end
                    end
                end
            end

            %% 2. Perform ICAT (task-priority inverse kinematics) for the current Action
            ydotbar = zeros(14,1);
            Qp = eye(14);
            for i = 1:length(tasksToExecute)
                [Qp, ydotbar] = iCAT_task(tasksToExecute{i}.A, tasksToExecute{i}.J, ...
                                           Qp, ydotbar, tasksToExecute{i}.xdotbar, ...
                                           1e-4, 0.01, 10);
            end

            %% 3. Last task: residual damping
            [~, ydotbar] = iCAT_task(eye(14), eye(14), Qp, ydotbar, zeros(14,1), 1e-4, 0.01, 10);
        end
    end
end