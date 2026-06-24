classdef TaskObjectMotion < Task
    % implementata task per ncop motion tpk1 in fase2, ogni braccio deve
    % tracciare il goal object indipendentemente come se fosse l unico
    % robot ( come da es e visto in teoria) usa wJo come jacob e cart error
    % wTog, wTo come reference
    properties
        constrained = false
    end

    methods
        function obj = TaskObjectMotion(robot_ID, taskID)
            obj.ID = robot_ID;
            obj.task_name = taskID;
            obj.xdotbar = zeros(6,1);
            obj.A = eye(6);
            obj.J = zeros(6,7);
        end

        function updateReference(obj, robot_system)
            robot = obj.getRobot(robot_system);
            [v_ang, v_lin] = CartError(robot.wTog, robot.wTo);
            obj.xdotbar = [Saturate(v_ang, 0.3); Saturate(v_lin, 0.3)];
        end

        function updateJacobian(obj, robot_system)
            robot = obj.getRobot(robot_system);
            if ~isempty(robot.tTo)
                robot.computeWJo();
                obj.J = robot.wJo;   % 6x7
            else
                obj.J = zeros(6,7);
            end
        end

        function updateActivation(obj, ~)
            obj.A = eye(6);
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