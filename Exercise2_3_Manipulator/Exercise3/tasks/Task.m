classdef Task < handle

    properties
        xdotbar = [] % reference task velocity
        J = []       % task Jacobian
        A = []       % task internal activation function
        ID
        task_name
    end

    methods (Abstract)
        updateReference(obj, robot_system)
        updateJacobian(obj, robot_system)
        updateActivation(obj, robot_system)
    end
end