classdef ActionManager < handle
    properties
        actions = {} % Cell array di azioni (ogni azione = stack di task)
        currentAction = 1       
        previousAction = []    
        inTransition = false   % Flag
        transitionStart = 0  % tempo di simulazione che indica inizio cambio
        transitionDuration = 4.0 %[s]
    end
 
    methods
        function obj = ActionManager(duration)
            if nargin > 0
                obj.transitionDuration = duration;
            end
        end
        
        function addAction(obj, taskStack)
            obj.actions{end+1} = taskStack;
        end
 
        function setCurrentAction(obj, actionIndex, currentTime, binary)
            if nargin < 4
                binary = false;
            end
            % Cambia azione salvando quella precedente e registrando il tempo di simulazione
            if actionIndex >= 1 && actionIndex <= length(obj.actions)
                if actionIndex ~= obj.currentAction
                    obj.previousAction = obj.currentAction;
                    obj.currentAction = actionIndex;
                    obj.transitionStart = currentTime; % tempo determ del simulatore
                    if binary
                        obj.inTransition = false;  % nessun blending
                    else
                        obj.inTransition = true;
                    end                
                end
            else
                error('Action index out of range');
            end
        end
        
        function [v_nu, qdot] = computeICAT(obj, robot, t)
            
            elapsed = 0;
            if obj.inTransition
                elapsed = t - obj.transitionStart;
                if elapsed >= obj.transitionDuration
                    obj.inTransition = false; % transizione completata
                    obj.previousAction = [];
                    elapsed = 0;
                end
            end
            
            currentTasks = obj.actions{obj.currentAction};
            
          
            if ~obj.inTransition
                tasksToExecute = currentTasks;
                for i = 1:length(tasksToExecute)
                    tasksToExecute{i}.updateReference(robot);
                    tasksToExecute{i}.updateJacobian(robot);
                    tasksToExecute{i}.updateActivation(robot);
                end
                if ~isempty(obj.previousAction)
                    oldTasks = obj.actions{obj.previousAction};
                    for j = 1:length(oldTasks)
                        isInCurrent = false;
                        for k = 1:length(currentTasks)
                            if oldTasks{j} == currentTasks{k}
                                isInCurrent = true;
                                break;
                            end
                        end
                        if ~isInCurrent
                            oldTasks{j}.A = zeros(size(oldTasks{j}.A));
                        end
                    end
                     obj.previousAction = []; 
                end
            else
                % SIAMO IN TRANSIZ si fonde azione vecchia e nuova
                oldTasks = obj.actions{obj.previousAction};
                
                tasksToExecute = currentTasks;
                
                % Aggiungiamo i vecchi task cioe in usicta nella nuova
                % azione
                for j = 1:length(oldTasks)
                    isShared = false;
                    for k = 1:length(currentTasks)
                        if oldTasks{j} == currentTasks{k}
                            isShared = true;
                            break;
                        end
                    end
                    % se task vecchio non è presente spengo
                    % lentamente
                    if ~isShared
                        tasksToExecute{end+1} = oldTasks{j};
                    end
                end
                
                % agg e applichiamo rampe attivzione
                for i = 1:length(tasksToExecute)
                    task = tasksToExecute{i};
                    task.updateReference(robot);
                    task.updateJacobian(robot);
                    task.updateActivation(robot);
                    
                    inCurrent = false;
                    inOld = false;
                    
                    for k = 1:length(currentTasks)
                        if task == currentTasks{k}, inCurrent = true;
                            break;
                        end
                    end
                    for k = 1:length(oldTasks)
                        if task == oldTasks{k}, inOld = true;
                            break;
                        end
                    end
                    
                    if inCurrent && ~inOld
                        % Task nuovo: entra gradualmente
                        task.A = task.A * IncreasingBellShapedFunction(0, obj.transitionDuration, 0, 1, elapsed);
                    elseif ~inCurrent && inOld
                        % Task vecchio: esce gradualmente
                        task.A = task.A * DecreasingBellShapedFunction(0, obj.transitionDuration, 0, 1, elapsed);
                    end
                end
            end
 
            % 2. Perform ICAT
            ydotbar = zeros(13,1);
            Qp = eye(13);
            for i = 1:length(tasksToExecute)
                [Qp, ydotbar] = iCAT_task(tasksToExecute{i}.A, tasksToExecute{i}.J, ...
                                           Qp, ydotbar, tasksToExecute{i}.xdotbar, ...
                                           1e-4, 0.01, 10);
            end
             [~, ydotbar] = iCAT_task(eye(13), eye(13), Qp, ydotbar, zeros(13,1), 1e-4, 0.01, 10);
             qdot = ydotbar(1:7);
            v_nu = ydotbar(8:13); 
        end
    end
end