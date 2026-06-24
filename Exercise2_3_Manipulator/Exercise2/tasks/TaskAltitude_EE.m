classdef TaskAltitude_EE < Task
    properties
        z_min = 0.15
        constrained = false

    end
    methods
        function obj = TaskAltitude_EE(robot_ID, taskID)
            obj.ID = robot_ID;
            obj.task_name = taskID;
        end

        function updateReference(obj, robot_system)
            if obj.ID == 'L'
                robot = robot_system.left_arm;
            elseif obj.ID == 'R'
                robot = robot_system.right_arm;
            end
            z = robot.wTt(3,4);
            % obj.xdotbar = 0.5 * (obj.z_min - z);
            raw = 0.5 * (obj.z_min - z);
            obj.xdotbar = max(-0.3, min(0.3, raw));  % saturazione scalare
        end

        function updateJacobian(obj, robot_system)
            if obj.ID == 'L'
                robot = robot_system.left_arm;
                obj.J = [robot.wJt(6,:), zeros(1,7)];
            elseif obj.ID == 'R'
                robot = robot_system.right_arm;
                obj.J = [zeros(1,7), robot.wJt(6,:)];
            end
        end

        function updateActivation(obj, robot_system)
            if obj.ID == 'L'
                robot = robot_system.left_arm;
            elseif obj.ID == 'R'
                robot = robot_system.right_arm;
            end
            z = robot.wTt(3,4);
            obj.A = DecreasingBellShapedFunction(obj.z_min, obj.z_min + 0.10, 0, 1, z);        end
    end
end