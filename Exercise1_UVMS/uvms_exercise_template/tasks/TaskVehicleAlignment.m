classdef TaskVehicleAlignment < Task
    % Align vehicle x-axis to nodule direction
    % Task per l allineamento del veicolo al asse x alla direzione del
    % nodulo - IMPORTANTE: L asse-x del veicolo si deve allineare alla
    % proiezione sul piano Orizz inerz che collega il veicolo al nodulo
    properties
        gain = 3
    end
    methods
        function obj = TaskVehicleAlignment()
            obj.A       = zeros(1);
            obj.J       = zeros(1, 13);
            obj.xdotbar = 0;
        end

        function updateReference(obj, robot)
            d_w = robot.goalPosition - robot.eta(1:3);
            d_h = [d_w(1); d_w(2); 0];
            if norm(d_h) < 1e-4
                obj.xdotbar = double(0);
                return;
            end
            d_h = d_h / norm(d_h);

            x_v = robot.wTv(1:3, 1);
            x_h = [x_v(1); x_v(2); 0];
            if norm(x_h) < 1e-4
                obj.xdotbar = double(0);
                return;
            end
            x_h = x_h / norm(x_h);
            rho = ReducedVersorLemma(x_h, d_h);  
            yaw_err = rho(3);  

            raw = obj.gain * yaw_err;
            obj.xdotbar = double(sign(raw) * min(abs(raw), 0.5));
        end

        function updateJacobian(obj, robot)
            R  = robot.wTv(1:3, 1:3);
            e3 = [0; 0; 1];
            J_vehicle = [zeros(1,3),  (e3' * R)];
            obj.J = [zeros(1,7),  J_vehicle];
        end

        function updateActivation(obj, robot)
            d_w = robot.goalPosition - robot.eta(1:3);
            d_h = [d_w(1); d_w(2); 0];
            if norm(d_h) < 1e-4
                obj.A = zeros(1);
                return;
            end
            d_h = d_h / norm(d_h);
            x_v = robot.wTv(1:3, 1);
            x_h = [x_v(1); x_v(2); 0] / max(norm([x_v(1); x_v(2); 0]), 1e-4);

            rho = ReducedVersorLemma(x_h, d_h);
            yaw_err = abs(rho(3));

            a = IncreasingBellShapedFunction(0.05, 0.3, 0, 1, yaw_err);
            obj.A = a * eye(1);
        end
    end
end