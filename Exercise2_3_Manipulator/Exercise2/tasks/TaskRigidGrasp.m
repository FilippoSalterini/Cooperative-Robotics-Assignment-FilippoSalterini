classdef TaskRigidGrasp < Task
    properties
        is_active = false
        constrained = true
    end
    methods
        function obj = TaskRigidGrasp(taskID)
            obj.task_name = taskID;
            obj.A = zeros(6);
            obj.J = zeros(6,14);
            obj.xdotbar = zeros(6,1);
        end

        function updateReference(obj, robot_system)
            obj.xdotbar = zeros(6,1);
        end

        function updateJacobian(obj, robot_system)
            robot_l = robot_system.left_arm;
            robot_r = robot_system.right_arm;

            r_skew_l = robot_l.wTt(1:3,1:3) * skew(robot_l.tTo(1:3,4));
            w_tSo_l = [eye(3), zeros(3); r_skew_l', eye(3)];
            wJo_l = w_tSo_l * robot_l.wJt;

            r_skew_r = robot_r.wTt(1:3,1:3) * skew(robot_r.tTo(1:3,4));
            w_tSo_r = [eye(3), zeros(3); r_skew_r', eye(3)];
            wJo_r = w_tSo_r * robot_r.wJt;

            obj.J = [wJo_l, -wJo_r];
        end

        function updateActivation(obj, robot_system)
            if obj.is_active
                obj.A = eye(6);
            else
                obj.A = zeros(6);
            end
        end

        function activate(obj)
            obj.is_active = true;
        end
    end
end