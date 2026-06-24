classdef ActionManager < handle
    properties
        actions = {}      % cell array of actions (each action = stack of tasks)
        currentAction = 1 % index of currently active action
        previousAction = []
        inTransition = false
        transitionStart = 0
        transitionDuration = 2.0
    end

    methods

        function obj = ActionManager()
        end

        function addAction(obj, taskStack)
            obj.actions{end+1} = taskStack;
        end

        function [ydotbar] = computeICAT(obj, bm_system, t)

            elapsed = 0;
            if obj.inTransition
                elapsed = t - obj.transitionStart;
                if elapsed >= obj.transitionDuration
                    obj.inTransition   = false;
                    obj.previousAction = [];
                    elapsed = 0;
                end
            end

            currentTasks = obj.actions{obj.currentAction};

            if ~obj.inTransition
                tasksToRun = currentTasks;
                for i = 1:length(tasksToRun)
                    tasksToRun{i}.updateReference(bm_system);
                    tasksToRun{i}.updateJacobian(bm_system);
                    tasksToRun{i}.updateActivation(bm_system);
                end
            else
                oldTasks = obj.actions{obj.previousAction};
                tasksToRun = currentTasks;
                for j = 1:length(oldTasks)
                    shared = false;
                    for k = 1:length(currentTasks)
                        if oldTasks{j} == currentTasks{k}
                            shared = true; break;
                        end
                    end
                    if ~shared
                        tasksToRun{end+1} = oldTasks{j};
                    end
                end

                alpha_in  = IncreasingBellShapedFunction(0, obj.transitionDuration, 0, 1, elapsed);
                alpha_out = DecreasingBellShapedFunction(0, obj.transitionDuration, 0, 1, elapsed);

                for i = 1:length(tasksToRun)
                    task = tasksToRun{i};
                    task.updateReference(bm_system);
                    task.updateJacobian(bm_system);
                    task.updateActivation(bm_system);

                    inCurr = false; inOld = false;
                    for k = 1:length(currentTasks)
                        if task == currentTasks{k}; inCurr = true; break; end
                    end
                    for k = 1:length(oldTasks)
                        if task == oldTasks{k}; inOld = true; break; end
                    end

                    if ~task.constrained
                        if inCurr && ~inOld
                            task.A = task.A * alpha_in;
                        elseif ~inCurr && inOld
                            task.A = task.A * alpha_out;
                        end
                    else
                        % constrained task: binary switch
                        if ~inCurr
                            task.A = task.A * 0;
                        end
                    end
                end
            end
            
            %% 2. Perform ICAT (task-priority inverse kinematics) for the current Action
            ydotbar = zeros(7,1);
            Qp = eye(7);
            for i = 1:length(tasksToRun)
                 %% TRANSITION FROM PREVIOUS ACTION SET TO NEXT ACTION SET
                [Qp, ydotbar] = iCAT_task(tasksToRun{i}.A, tasksToRun{i}.J, ...
                                           Qp, ydotbar, tasksToRun{i}.xdotbar, ...
                                           1e-4, 0.01, 10);
            end
            %% 3. Last task: residual damping
            [~, ydotbar] = iCAT_task(eye(7), eye(7), Qp, ydotbar, zeros(7,1), 1e-4, 0.01, 10);
        end

       function setCurrentAction(obj, actionIndex, currentTime)
                if actionIndex >= 1 && actionIndex <= length(obj.actions)
                    if actionIndex ~= obj.currentAction
                        obj.previousAction = obj.currentAction;
                        obj.currentAction  = actionIndex;
                        obj.transitionStart = currentTime;
                        obj.inTransition   = true;
                    end
                else
                    error('Action index out of range');
                end
        end
    end
end