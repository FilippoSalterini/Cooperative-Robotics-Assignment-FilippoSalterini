classdef TaskVehicleXYAlign < Task
    % Task che mi garantisce che il nodule sia all interno del ws del
    % braccio - corregge orientamento braccio prima dell atterraggio

    properties
    reach_activate = 1
    reach_max      = 2.5
    gain           = 1.2
    vmax           = 0.5
end

    methods
        function obj = TaskVehicleXYAlign()
            obj.A       = zeros(2);
            obj.J       = zeros(2, 13);
            obj.xdotbar = zeros(2, 1);
        end
        function updateReference(obj, robot)
            dxy = robot.goalPosition(1:2) - robot.eta(1:2);
            
            if norm(dxy) < 1e-4
                obj.xdotbar = zeros(2,1);
                return;
            end
            
            vel = obj.gain * dxy;
            if norm(vel) > obj.vmax
                vel = vel / norm(vel) * obj.vmax;
            end
            obj.xdotbar = vel;
        end

        function updateJacobian(obj, robot)
            R    = robot.wTv(1:3, 1:3);
            e1e2 = [1 0 0; 0 1 0];
            J_vehicle = [e1e2 * R,  zeros(2,3)];
            obj.J = [zeros(2,7),  J_vehicle];
        end

        function updateActivation(obj, robot)
            dist = norm(robot.goalPosition(1:2) - robot.eta(1:2));
            a    = IncreasingBellShapedFunction( ...
                       obj.reach_activate, obj.reach_max, 0, 1, dist);
            obj.A = a * eye(2);
        end
    end
end