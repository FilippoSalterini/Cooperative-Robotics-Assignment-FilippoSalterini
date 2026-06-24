classdef TaskVehicle < Task
    %task per guidare Frame veicolo verso il frame del goal wTgv

    properties
        gain = 0.8
        vmax = 0.5 %ang
        lmax = 0.5 %lin
    end

    methods

        function obj = TaskVehicle()
            obj.A = eye(6);
            obj.J = zeros (6, 13);
            obj.xdotbar = zeros (6, 1);
        end

        function updateReference (obj, robot)
        [v_ang, v_lin] = CartError(robot.wTgv, robot.wTv);
        obj.xdotbar = obj.gain * [v_ang; v_lin];
        obj.xdotbar(1:3) = Saturate(obj.xdotbar(1:3), obj.vmax);
        obj.xdotbar(4:6) = Saturate(obj.xdotbar(4:6), obj.vmax);
        end

        function updateJacobian(obj, robot)
        R = robot.wTv(1:3, 1:3);
        J_v = [zeros(3,3) R; ...
            R zeros(3,3)];
        obj.J = [zeros(6,7), J_v];
        end

        function updateActivation(obj,~)
            obj.A = eye(6);
        end
    end
end