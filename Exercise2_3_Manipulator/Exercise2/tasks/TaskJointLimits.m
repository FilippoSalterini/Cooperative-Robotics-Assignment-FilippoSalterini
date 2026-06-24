classdef TaskJointLimits < Task
    properties
        constrained = false
    end
    methods
        function obj = TaskJointLimits(robot_ID, taskID)
            obj.ID = robot_ID;
            obj.task_name = taskID;
        end

        function updateReference(obj, robot_system)
            if obj.ID == 'L'
                robot = robot_system.left_arm;
            elseif obj.ID == 'R'
                robot = robot_system.right_arm;
            end
            q_mid = (robot.jlmin + robot.jlmax) / 2;
            obj.xdotbar = 0.5 * (q_mid - robot.q);
        end

        function updateJacobian(obj, robot_system)
            if obj.ID == 'L'
                obj.J = [eye(7), zeros(7,7)];
            elseif obj.ID == 'R'
                obj.J = [zeros(7,7), eye(7)];
            end
        end

        function updateActivation(obj, robot_system)
            if obj.ID == 'L'
                robot = robot_system.left_arm;
            elseif obj.ID == 'R'
                robot = robot_system.right_arm;
            end
            sigma = 0.5;
            A = zeros(7);
            for i = 1:7
            a_up  = IncreasingBellShapedFunction(robot.jlmax(i)-sigma, robot.jlmax(i), 0, 1, robot.q(i));
            a_low = DecreasingBellShapedFunction(robot.jlmin(i), robot.jlmin(i)+sigma, 0, 1, robot.q(i));                
            A(i,i) = max(a_up, a_low);
            end
            obj.A = A;
        end
    end
end