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
            robot = obj.getRobot(robot_system);
            q_mid = (robot.jlmin + robot.jlmax) / 2;
            obj.xdotbar = 0.5 * (q_mid - robot.q);
        end

        function updateJacobian(obj, ~)
            obj.J = eye(7);
        end

        function updateActivation(obj, robot_system)
            robot = obj.getRobot(robot_system);
            sigma = 0.1;
            A = zeros(7);
            for i = 1:7
                a_up  = IncreasingBellShapedFunction(robot.jlmax(i)-sigma, robot.jlmax(i), 0, 1, robot.q(i));
                a_low = DecreasingBellShapedFunction(robot.jlmin(i), robot.jlmin(i)+sigma, 0, 1, robot.q(i));
                A(i,i) = max(a_up, a_low);
            end
            obj.A = A;
        end

        function robot = getRobot(obj, robot_system)
            if obj.ID == 'L'
                robot = robot_system.left_arm;
            else
                robot = robot_system.right_arm;
            end
        end
    end
end
