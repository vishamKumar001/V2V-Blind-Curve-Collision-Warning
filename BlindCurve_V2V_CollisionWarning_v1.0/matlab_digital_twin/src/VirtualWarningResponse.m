classdef VirtualWarningResponse < handle
    % VirtualWarningResponse Advisory-only driver response simulator for twin Vehicle A.
    % Supports two modes:
    %   - "BrakeOnly"       : longitudinal braking after ReactionTimeS
    %   - "FollowSafetyPath": driver steers along suggested SafetyPathPlanner corridor
    %                         (rate-limited lateral shift) + applies recommended braking.
    % No real actuator command is sent; modifies MATLAB twin Vehicle A state only.

    properties
        ReactionTimeS double = 0.25
        DecelerationMps2 double = 3.0
        MaxLateralRateMps double = 2.2
        Mode string = "BrakeOnly"   % "BrakeOnly" | "FollowSafetyPath"

        HighSinceS double = NaN
        Active logical = false
        LastStatus string = "CLEAR"

        LatchedTargetOffsetM double = NaN
        LatchedDecelMps2 double = NaN
        LatchedManeuver string = ""
    end

    methods
        function reset(obj)
            obj.HighSinceS = NaN;
            obj.Active = false;
            obj.LastStatus = "CLEAR";
            obj.LatchedTargetOffsetM = NaN;
            obj.LatchedDecelMps2 = NaN;
            obj.LatchedManeuver = "";
        end

        function active = step(obj, plant, status, enabled, safetyPlan)
            % step Advance driver response on plant.StateA.
            % Compatible with 4-arg calls (BrakeOnly) and 5-arg calls (with safetyPlan).
            if nargin < 5
                safetyPlan = [];
            end

            status = upper(string(status));
            obj.LastStatus = status;

            if ~enabled
                obj.reset();
                active = false;
                return;
            end

            t  = plant.SimTimeS;
            dt = plant.TimeStepS;

            if status == "HIGH"
                if isnan(obj.HighSinceS)
                    obj.HighSinceS = t;
                end
                if (t - obj.HighSinceS) >= obj.ReactionTimeS - 1e-9
                    obj.Active = true;
                    if obj.Mode == "FollowSafetyPath" && ~isempty(safetyPlan) && ...
                            isfield(safetyPlan, 'Needed') && safetyPlan.Needed
                        % QNX lateral shifts are relative to the current vehicle
                        % offset. Latch the first fresh QNX target for this HIGH
                        % event so the target does not drift as the vehicle moves.
                        isQNXPlan = isfield(safetyPlan, 'IsQNX') && ...
                            logical(safetyPlan.IsQNX);
                        if isQNXPlan
                            shouldLatch = isnan(obj.LatchedTargetOffsetM);
                        else
                            % Preserve the original offline MATLAB behaviour:
                            % accept a newly proposed corridor if it is more
                            % conservative than the currently latched one.
                            shouldLatch = isnan(obj.LatchedTargetOffsetM) || ...
                                abs(safetyPlan.TargetLaneOffsetM) > ...
                                abs(obj.LatchedTargetOffsetM);
                        end
                        if shouldLatch
                            obj.LatchedTargetOffsetM = safetyPlan.TargetLaneOffsetM;
                            obj.LatchedDecelMps2 = safetyPlan.TargetDecelMps2;
                            obj.LatchedManeuver = string(safetyPlan.ManeuverLabel);
                        end
                    end
                end
            elseif status == "CLEAR"
                obj.HighSinceS = NaN;
                obj.Active = false;
                obj.LatchedTargetOffsetM = NaN;
                obj.LatchedDecelMps2 = NaN;
                obj.LatchedManeuver = "";
            end % STALE holds an already active virtual response until a fresh CLEAR.

            if obj.Active
                decelToUse = obj.DecelerationMps2;
                if obj.Mode == "FollowSafetyPath" && ~isnan(obj.LatchedDecelMps2)
                    decelToUse = obj.LatchedDecelMps2;
                end
                plant.StateA.Speed = max(0.0, plant.StateA.Speed - decelToUse * dt);

                if obj.Mode == "FollowSafetyPath" && ~isnan(obj.LatchedTargetOffsetM)
                    errN = obj.LatchedTargetOffsetM - plant.StateA.LaneOffset;
                    maxStep = obj.MaxLateralRateMps * dt;
                    if abs(errN) <= maxStep
                        plant.StateA.LaneOffset = obj.LatchedTargetOffsetM;
                    else
                        plant.StateA.LaneOffset = plant.StateA.LaneOffset + sign(errN) * maxStep;
                    end
                end
            end

            active = obj.Active;
        end
    end
end
