classdef VehicleTwinPlant < handle
    % VehicleTwinPlant Closed-loop physical ground-truth twin of Vehicle A and Vehicle B
    % moving in opposite directions on a blind curved road at fixed dt (default 0.02 s / 50 Hz).

    properties
        Road CurvedRoadModel
        TimeStepS double = 0.02

        % Scenario parameters
        InitXA double = 40.0
        InitXB double = -40.0
        SpeedA double = 15.0
        SpeedB double = 12.0
        LaneOffsetA double = 0.0     % 0 m = shared centerline (head-on); >0 = lateral separation
        LaneOffsetB double = 0.0

        % Live ground-truth states
        SimTimeS double = 0.0
        StepCount double = 0
        StateA struct
        StateB struct
        History table
    end

    methods
        function obj = VehicleTwinPlant(roadModel, cfg)
            if nargin >= 1 && ~isempty(roadModel)
                obj.Road = roadModel;
            else
                obj.Road = CurvedRoadModel("Sinusoidal", 10.0, 25.0, 60.0);
            end
            if nargin >= 2 && isstruct(cfg)
                obj.applyConfig(cfg);
            end
            obj.reset();
        end

        function applyConfig(obj, cfg)
            fields = {'TimeStepS', 'InitXA', 'InitXB', 'SpeedA', 'SpeedB', 'LaneOffsetA', 'LaneOffsetB'};
            for i = 1:numel(fields)
                f = fields{i};
                if isfield(cfg, f)
                    obj.(f) = cfg.(f);
                end
            end
        end

        function reset(obj)
            obj.SimTimeS  = 0.0;
            obj.StepCount = 0;

            [ax, ay, ah, ak, aw] = obj.Road.stateAtX(obj.InitXA, obj.SpeedA, -1, obj.LaneOffsetA);
            [bx, by, bh, bk, bw] = obj.Road.stateAtX(obj.InitXB, obj.SpeedB, +1, obj.LaneOffsetB);

            obj.StateA = struct('ID', "VEHICLE_A", 'XQuery', obj.InitXA, 'X', ax, 'Y', ay, ...
                'Speed', obj.SpeedA, 'Heading', ah, 'Curvature', ak, 'YawRate', aw, 'DirSign', -1, 'LaneOffset', obj.LaneOffsetA);
            obj.StateB = struct('ID', "VEHICLE_B", 'XQuery', obj.InitXB, 'X', bx, 'Y', by, ...
                'Speed', obj.SpeedB, 'Heading', bh, 'Curvature', bk, 'YawRate', bw, 'DirSign', +1, 'LaneOffset', obj.LaneOffsetB);

            obj.History = table();
            obj.appendHistory();
        end

        function step(obj)
            % step Advance both ground-truth vehicles by TimeStepS along the curved road.
            dt = obj.TimeStepS;
            [ax, ay, ah, ak, aw, aq] = obj.Road.stepAlongRoad( ...
                obj.StateA.XQuery, obj.StateA.Speed, -1, obj.StateA.LaneOffset, dt);
            [bx, by, bh, bk, bw, bq] = obj.Road.stepAlongRoad( ...
                obj.StateB.XQuery, obj.StateB.Speed, +1, obj.StateB.LaneOffset, dt);

            obj.StateA.XQuery = aq; obj.StateA.X = ax; obj.StateA.Y = ay;
            obj.StateA.Heading = ah; obj.StateA.Curvature = ak; obj.StateA.YawRate = aw;

            obj.StateB.XQuery = bq; obj.StateB.X = bx; obj.StateB.Y = by;
            obj.StateB.Heading = bh; obj.StateB.Curvature = bk; obj.StateB.YawRate = bw;

            obj.StepCount = obj.StepCount + 1;
            obj.SimTimeS  = obj.StepCount * dt;
            obj.appendHistory();
        end

        function [truthFutureA, truthFutureB, trueMinSep, trueClosestT, trueBodyOverlap] = lookaheadGroundTruth(obj, horizonS)
            % lookaheadGroundTruth Roll forward an isolated copy of the true curved-road plant
            % to serve as the oracle for evaluating CTRV/CV prediction accuracy.
            if nargin < 2 || isempty(horizonS)
                horizonS = 5.0;
            end
            dt = 0.05;
            nSteps = round(horizonS / dt);

            axq = obj.StateA.XQuery; bxq = obj.StateB.XQuery;
            ax0 = obj.StateA.X;      ay0 = obj.StateA.Y;
            bx0 = obj.StateB.X;      by0 = obj.StateB.Y;

            truthFutureA = zeros(nSteps + 1, 2);
            truthFutureB = zeros(nSteps + 1, 2);
            truthFutureA(1, :) = [ax0, ay0];
            truthFutureB(1, :) = [bx0, by0];

            seps = zeros(nSteps + 1, 1);
            seps(1) = hypot(bx0 - ax0, by0 - ay0);
            trueBodyOverlap = false;

            for k = 1:nSteps
                [ax, ay, ah, ~, ~, axq] = obj.Road.stepAlongRoad(axq, obj.StateA.Speed, -1, obj.StateA.LaneOffset, dt);
                [bx, by, bh, ~, ~, bxq] = obj.Road.stepAlongRoad(bxq, obj.StateB.Speed, +1, obj.StateB.LaneOffset, dt);
                truthFutureA(k+1, :) = [ax, ay];
                truthFutureB(k+1, :) = [bx, by];
                d = hypot(bx - ax, by - ay);
                seps(k+1) = d;
                if d <= 2.2 || obj.checkBodyProximity(ax, ay, ah, bx, by, bh)
                    trueBodyOverlap = true;
                end
            end

            [trueMinSep, idx] = min(seps);
            trueClosestT = (idx - 1) * dt;
        end

        function sep = currentSeparation(obj)
            sep = hypot(obj.StateB.X - obj.StateA.X, obj.StateB.Y - obj.StateA.Y);
        end

        function blocked = isCurrentLOSBlocked(obj)
            blocked = obj.Road.isLOSBlocked(obj.StateA.X, obj.StateA.Y, obj.StateB.X, obj.StateB.Y);
        end
    end

    methods (Access = private)
        function overlap = checkBodyProximity(obj, ax, ay, ah, bx, by, bh)
            [acx, acy] = obj.Road.getVehicleBoxCorners(ax, ay, ah);
            [bcx, bcy] = obj.Road.getVehicleBoxCorners(bx, by, bh);
            overlap = any(inpolygon(acx(1:4), acy(1:4), bcx, bcy)) || ...
                      any(inpolygon(bcx(1:4), bcy(1:4), acx, acy));
        end

        function appendHistory(obj)
            sep = obj.currentSeparation();
            losBlk = obj.isCurrentLOSBlocked();
            row = table(obj.SimTimeS, ...
                obj.StateA.X, obj.StateA.Y, obj.StateA.Speed, obj.StateA.Heading, obj.StateA.YawRate, ...
                obj.StateB.X, obj.StateB.Y, obj.StateB.Speed, obj.StateB.Heading, obj.StateB.YawRate, ...
                sep, losBlk, ...
                'VariableNames', {'TimeS', ...
                'AX', 'AY', 'ASpeed', 'AHeading', 'AYawRate', ...
                'BX', 'BY', 'BSpeed', 'BHeading', 'BYawRate', ...
                'TrueSeparationM', 'LOSBlocked'});
            if isempty(obj.History)
                obj.History = row;
            else
                obj.History = [obj.History; row];
            end
        end
    end
end
