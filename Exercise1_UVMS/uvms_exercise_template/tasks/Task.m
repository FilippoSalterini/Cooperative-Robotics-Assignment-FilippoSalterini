classdef Task < handle

    properties
        xdotbar = [] % reference task velocity
        J = []       % task Jacobian
        A = []       % task internal activation function
    end

    methods (Abstract)
        updateReference(obj, robot)
        updateJacobian(obj, robot)
        updateActivation(obj, robot)
    end
end