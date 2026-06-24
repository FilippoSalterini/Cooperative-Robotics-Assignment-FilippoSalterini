classdef TaskStop < Task
    properties
        constrained = false
    end
    methods
        function obj = TaskStop(taskID)
            obj.task_name = taskID;
            obj.A = zeros(14);
            obj.J = eye(14);
            obj.xdotbar = zeros(14,1);
        end

        function updateReference(obj, robot_system)
            obj.xdotbar = zeros(14,1);
        end

        function updateJacobian(obj, robot_system)
            obj.J = eye(14);
        end

        function updateActivation(obj, robot_system)
            obj.A = eye(14);
        end
    end
end