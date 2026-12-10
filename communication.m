classdef communication < handle
    % Communication module for multi-vehicle disturbance data sharing.
    % When a vehicle's estimated disturbance (from observer X_i2_hat)
    % exceeds the threshold, its position and estimate are logged.
    % Any vehicle can query the log.

    properties (Constant)
        threshold = 0.01;
    end

    properties (Access = private)
        entries = struct('vehicle_id', {}, 'time', {}, ...
                         'position', {}, 'disturbance', {});
    end

    methods
        function record(obj, vehicle_id, t, position, disturbance)
            % Log position and disturbance if |disturbance| > threshold
            if norm(disturbance) <= communication.threshold
                return;
            end
            e.vehicle_id = vehicle_id;
            e.time = t;
            e.position = position(:)';
            e.disturbance = disturbance(:)';
            obj.entries(end + 1) = e;
        end

        function data = query(obj, vehicle_id)
            % Return all recorded entries. Pass a vehicle_id to filter.
            if nargin < 2
                data = obj.entries;
            else
                ids = [obj.entries.vehicle_id];
                data = obj.entries(ids == vehicle_id);
            end
        end

        function data = query_recent(obj, t_window)
            % Return entries from the last t_window seconds
            if isempty(obj.entries)
                data = [];
                return;
            end
            times = [obj.entries.time];
            data = obj.entries(times >= max(times) - t_window);
        end

        function n = count(obj)
            n = numel(obj.entries);
        end
    end
end
