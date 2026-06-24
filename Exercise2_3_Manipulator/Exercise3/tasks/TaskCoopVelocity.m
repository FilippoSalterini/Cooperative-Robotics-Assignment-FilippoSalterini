classdef TaskCoopVelocity < Task
    % tracco la coop vel dell oggetto come constraint a priorita piu alta
    % in fase 2 - xdotbar è setttato esternamente dalla coord policy
    properties
        constrained = true
    end

    methods
        function obj = TaskCoopVelocity(robot_ID, taskID)
            obj.ID = robot_ID;
            obj.task_name = taskID;
            obj.xdotbar = zeros(6,1);
            obj.A = zeros(6);
        end

        function updateReference(obj, robot_system)
        end

        function updateJacobian(obj, robot_system)
            robot = obj.getRobot(robot_system);
            if ~isempty(robot.tTo)
                robot.computeWJo();
                obj.J = robot.wJo;
            else
                obj.J = robot.wJo;   % 6x7
            end
        end

        function updateActivation(obj, ~)
            obj.A = eye(6);
        end

        function setCoopVelocity(obj, xdot_coop)
            obj.xdotbar = xdot_coop;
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
