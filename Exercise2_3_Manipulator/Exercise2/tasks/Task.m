classdef Task < handle

    properties
        xdotbar = [] % reference task velocity
        J = []       % task Jacobian
        A = []       % task internal activation function
        ID
        task_name
    end

    methods (Abstract)
        updateReference(obj, robot_systems)
        updateJacobian(obj, robot_systems)
        updateActivation(obj, robot_systems)
    end
end