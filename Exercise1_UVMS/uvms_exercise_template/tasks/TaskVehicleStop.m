classdef TaskVehicleStop < Task
    % Task di sicurezza/vincolo per congelare il veicolo
    % Il veicolo non si muove - all'interno del NULL space solo il braccio
    % può generare movimento per la manipolazione.
    
    methods
        function obj = TaskVehicleStop()
            obj.A       = zeros(6);
            obj.J       = zeros(6, 13);
            obj.xdotbar = zeros(6, 1);
        end
        function updateReference(obj, robot)
            obj.xdotbar = zeros(6, 1);
        end
        
        function updateJacobian(obj, robot)
            % blocco direttamente le velocita nel frame del veicolo v_nu
            % utilizzando eye(6) evito inv di matrici di rotazione e 
            % garantisco mx stabilita num dell icat
            J_vehicle = eye(6);
            
            obj.J = [zeros(6,7), J_vehicle];
        end
        
        function updateActivation(obj, robot)
            obj.A = eye(6);
        end
    end
end