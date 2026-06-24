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
            robot = obj.getRobot(robot_system);
            z = robot.wTt(3,4);
            raw = 0.5 * (obj.z_min - z);
            obj.xdotbar = max(0, min(0.3, raw));
        end

        function updateJacobian(obj, robot_system)
            robot = obj.getRobot(robot_system);
            obj.J = robot.wJt(6,:);   % 1x7
        end

        function updateActivation(obj, robot_system)
            robot = obj.getRobot(robot_system);
            z = robot.wTt(3,4);
            obj.A = DecreasingBellShapedFunction(obj.z_min, obj.z_min + 0.10, 0, 1, z);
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
