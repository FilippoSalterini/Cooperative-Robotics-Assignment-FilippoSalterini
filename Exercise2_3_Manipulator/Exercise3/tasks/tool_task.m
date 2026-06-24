classdef tool_task < Task   
    %Tool position control for a single arm
    properties
        constrained = false
    end

    methods
        function obj=tool_task(robot_ID,taskID)
            obj.ID=robot_ID;
            obj.task_name=taskID;
        end
        function updateReference(obj, robot_system)
                    robot = obj.getRobot(robot_system);
                    [v_ang, v_lin] = CartError(robot.wTg, robot.wTt);
                    robot.dist_to_goal = v_lin;
                    robot.rot_to_goal  = v_ang;
                    obj.xdotbar = [v_ang; v_lin];
                    obj.xdotbar(1:3) = Saturate(obj.xdotbar(1:3), 0.3);
                    obj.xdotbar(4:6) = Saturate(obj.xdotbar(4:6), 0.3);
        end
        function updateJacobian(obj, robot_system)
            robot = obj.getRobot(robot_system);
            obj.J = robot.wJt;   % 6x7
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