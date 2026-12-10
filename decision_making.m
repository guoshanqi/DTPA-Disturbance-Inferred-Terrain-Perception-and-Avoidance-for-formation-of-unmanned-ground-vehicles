classdef decision_making < handle
    % Weighted-average consensus across all vehicles.
    % Each vehicle's disturbance magnitude is used as its weight.
    % Consensus is computed as:
    %   weighted_pos = sum(|d_i| * pos_i) / sum(|d_i|)
    %   weighted_dist = sum(|d_i| * d_i) / sum(|d_i|)

    properties (Access = private)
        n_vehicles
        positions       % [n x 2] latest positions
        disturbances    % [n x 2] latest disturbance estimates
    end

    methods
        function obj = decision_making(n_vehicles)
            obj.n_vehicles = n_vehicles;
            obj.positions = zeros(n_vehicles, 2);
            obj.disturbances = zeros(n_vehicles, 2);
        end

        function update(obj, vehicle_id, position, disturbance)
            obj.positions(vehicle_id, :) = position(:)';
            obj.disturbances(vehicle_id, :) = disturbance(:)';
        end

        function [weighted_pos, weighted_dist] = consensus(obj)
            w = vecnorm(obj.disturbances, 2, 2)';  % 1 x n, disturbance magnitude
            total_w = sum(w);

            if total_w < 1e-3
                weighted_pos = [0, 0];
                weighted_dist = [0, 0];
                return;
            end

            weighted_pos = sum(w' .* obj.positions, 1) / total_w;
            weighted_dist = sum(w' .* obj.disturbances, 1) / total_w;
        end

        function ids = get_disturbed_ids(obj, threshold)
            % Return indices of vehicles with non-negligible disturbance.
            if nargin < 2
                threshold = 1e-3;
            end
            w = vecnorm(obj.disturbances, 2, 2);
            ids = find(w > threshold)';
        end
    end
end
