classdef TaskStop < Task
    %logica simile dell es2 ma adattataa in es3
    properties
        constrained = false
    end
    methods
        function obj = TaskStop(robot_ID, taskID)
            obj.ID = robot_ID;
            obj.task_name = taskID;
            obj.A = eye(7);
            obj.J = eye(7);
            obj.xdotbar = zeros(7,1);
        end

        function updateReference(obj, ~)
            obj.xdotbar = zeros(7,1);
        end

        function updateJacobian(obj, ~)
            obj.J = eye(7);
        end

        function updateActivation(obj, ~)
            obj.A = eye(7);
        end
    end
end