classdef TaskAltitude < Task
    % Task di sicurezza per mantenere il veicolo sopra il fondo - funge da
    % funzione BARRIERA
    properties
        alt_max = 1.5   % altitudine sotto la quale la task si attiva
        alt_min = 0.5   % altitudine sotto la quale la task è totalmente attiva
        gain    = 1.5   % guadagno per la spinta di sicurezza
    end
    
    methods
        function obj = TaskAltitude()
            obj.A       = zeros(1);
            obj.J       = zeros(1, 13);
            obj.xdotbar = 0;
        end
        
        function updateReference(obj, robot)
            % Genera una velocità verso l'alt , ositiva,  proporzionale a quanto 
            % siamo penetrati all'interno della zona di sicurezza
            err = max(0, obj.alt_max - robot.altitude); 
            obj.xdotbar = double(obj.gain * err);
        end
        
        function updateJacobian(obj, robot)
            R  = robot.wTv(1:3, 1:3);
            e3 = [0; 0; 1];
            % Jacobiano geometrico proiettato sull'asse Z del mondo
            J_vehicle = [(e3' * R),  zeros(1,3)];
            obj.J = [zeros(1,7),  J_vehicle];
        end
        
        function updateActivation(obj, robot)
            % Da alt_max a alt_min l'attivazione sale  da 0 a 1
            a = DecreasingBellShapedFunction(obj.alt_min, obj.alt_max, 0, 1, robot.altitude);
            obj.A = a * eye(1);
        end
    end
end