classdef TaskJointLimits < Task
    % TaskJointLimits
    % Task dimensione 7

    properties
        margin = 0.1  
        gain   = 2.0
    end

    methods
        function obj = TaskJointLimits()
            obj.A       = zeros(7);       %inizializzo a zero e lo riempio con updActivation
            obj.J       = zeros(7, 13);
            obj.xdotbar = zeros(7, 1);
        end

        function updateReference(obj, robot)
            n   = length(robot.q);
            ref = zeros(n, 1);
            for i = 1:n
                midrange = (robot.jlmax(i) + robot.jlmin(i)) / 2;
                ref(i)   = obj.gain * (midrange - robot.q(i));
            end
            obj.xdotbar = Saturate(ref, 0.5);
        end

        function updateJacobian(obj, ~)
            obj.J = [eye(7),  zeros(7,6)];
        end

        function updateActivation(obj, robot)
            n = length(robot.q);
            a = zeros(n, 1);
            for i = 1:n
                a_low  = DecreasingBellShapedFunction( ...
                    robot.jlmin(i) + obj.margin, ...
                    robot.jlmin(i) + 3*obj.margin, 0, 1, robot.q(i));
                a_high = IncreasingBellShapedFunction( ...
                    robot.jlmax(i) - 3*obj.margin, ...
                    robot.jlmax(i) - obj.margin,   0, 1, robot.q(i));
                a(i) = max(a_low, a_high);
            end
            obj.A = diag(a);
        end
    end
end