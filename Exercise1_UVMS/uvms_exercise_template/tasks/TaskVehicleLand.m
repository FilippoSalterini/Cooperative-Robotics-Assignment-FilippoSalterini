classdef TaskVehicleLand < Task
    % Task per controllare la discesa del veicolo fino al contatto con il fondo.
    
    properties
        gain        = 1.5
        alt_land    = 0.1
        alt_descend = 3.0  
        vmax        = 0.5  
    end
    
    methods
        function obj = TaskVehicleLand()
            obj.A       = zeros(1);  % inattivo fino a updateActivation
            obj.J       = zeros(1, 13);
            obj.xdotbar = 0;
        end
                
        function updateReference(obj, robot)
            % calcolo err rispeto a quota di landing
            % err > 0 -> deve scendere (xdotbar < 0)
            % err < 0 -> deve risalire (xdotbar > 0)
            err = robot.altitude - obj.alt_land;
            raw_velocity = -obj.gain * err;
            
            obj.xdotbar = max(-obj.vmax, min(obj.vmax, raw_velocity));
        end
        
        function updateJacobian(obj, robot)
            R  = robot.wTv(1:3, 1:3);
            e3 = [0; 0; 1];
            J_vehicle = [(e3' * R),  zeros(1,3)];
            obj.J = [zeros(1,7),  J_vehicle];
        end
        
        function updateActivation(obj, robot)
            if robot.altitude > obj.alt_descend
                % task completamente spento fuori da zona di landing
                a = 0;
            elseif robot.altitude < obj.alt_land
                % A terra: task attivo al massimo
                a = 1;
            else
                % interno alla zona di landing l'attivazione cresce da 0 a 1
                % man mano che la distanza percorsa dall'inizio della discesa aumenta.
                dist_in_landing_zone = obj.alt_descend - robot.altitude;
                max_landing_distance = obj.alt_descend - obj.alt_land;
                
                a = IncreasingBellShapedFunction(0, max_landing_distance, 0, 1, dist_in_landing_zone);
            end
            
            obj.A = a * eye(1);
        end
         
    end
end