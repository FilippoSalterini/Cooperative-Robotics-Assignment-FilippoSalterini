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
            if(obj.ID=='L')
                robot=robot_system.left_arm;
            elseif(obj.ID=='R')
                robot=robot_system.right_arm;    
            end
        if obj.task_name == "LT" || obj.task_name == "RT"
            % Phase 1: traccia grasping point
            [v_ang, v_lin] = CartError(robot.wTg, robot.wTt);
            robot.dist_to_goal = v_lin;
            robot.rot_to_goal  = v_ang;
        else
            % Phase 2: traccia object goal
            [v_ang, v_lin] = CartError(robot.wTog, robot.wTo);
            robot.dist_to_goal = v_lin;
            robot.rot_to_goal  = v_ang;
        end
    
        obj.xdotbar = [v_ang; v_lin];

         obj.xdotbar(1:3) = Saturate(obj.xdotbar(1:3), 0.3);
         obj.xdotbar(4:6) = Saturate(obj.xdotbar(4:6), 0.3);
        end
        
                function updateJacobian(obj, robot_system)
            if obj.ID == 'L'
                robot = robot_system.left_arm;
            elseif obj.ID == 'R'
                robot = robot_system.right_arm;
            end
        
            if obj.task_name == "LT" || obj.task_name == "RT"
                % Phase 1: Jacobiano tool
                tool_jacobian = robot.wJt;
            else
                % Phase 2: Jacobiano oggetto
                r_skew = skew(robot.tTo(1:3,4));
                r_skew = robot.wTt(1:3,1:3) * r_skew;
                w_tSo  = [eye(3), zeros(3); r_skew', eye(3)];
                robot.wJo = w_tSo * robot.wJt;
                tool_jacobian = robot.wJo;
            end
        
            if obj.ID == 'L'
                obj.J = [tool_jacobian, zeros(6,7)];
            elseif obj.ID == 'R'
                obj.J = [zeros(6,7), tool_jacobian];
            end
        end

        function updateActivation(obj, robot_system)
            obj.A = eye(6);
        end
    end
end