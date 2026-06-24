classdef TaskHorizontalAltitude < Task
    % TaskHorizontalAltitude

    properties
        gain      = 2.0  
        theta_min = 0.05
        theta_max = 0.3   
        vmax      = 0.3   
    end

    methods
        function obj = TaskHorizontalAltitude()
            obj.A       = zeros(1);
            obj.J       = zeros(1, 13);
            obj.xdotbar = 0;
        end
        function updateReference(obj, robot)
            R  = robot.wTv(1:3, 1:3);
            e3 = [0; 0; 1];
            z_v = R(:, 3);

            a = cross(z_v, e3); 
            theta = atan2(norm(a), dot(z_v, e3));

            if norm(a) < 1e-6 || theta < 1e-6
                obj.xdotbar = double(0);
                return;
            end
            raw = obj.gain * theta;
            obj.xdotbar = double(sign(raw) * min(abs(raw), obj.vmax));
        end

        function updateJacobian(obj, robot)
            R  = robot.wTv(1:3, 1:3);
            e3 = [0; 0; 1];
            z_v = R(:, 3);

            a = cross(z_v, e3);
            if norm(a) < 1e-6
                obj.J = zeros(1, 13);
                return;
            end
            a_hat = a / norm(a);
            obj.J = [zeros(1,7), zeros(1,3), (a_hat' * R)];
        end

        function updateActivation(obj, robot)
            R  = robot.wTv(1:3, 1:3);
            e3 = [0; 0; 1];
            z_v = R(:, 3);
            theta = atan2(norm(cross(z_v, e3)), dot(z_v, e3));

            a = IncreasingBellShapedFunction(obj.theta_min, obj.theta_max, 0, 1, theta);
            obj.A = a * eye(1);
        end
    end
end